"""Run matched baseline/PI/adaptive experiments and export analysis + T1 replay."""
from __future__ import annotations

import argparse
import csv
import json
import math
from collections import deque
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .model import (ROOT, FW, Config, FastPath, Supervisor, Scv2Policy, EnergyPI,
                   Learner, clip, excitation, source_manifest, dashboard_contract, PowerDisturbance, referee_packet, WeightedLearner)

MODES = ('legacy', 'pi', 'adaptive')
LABELS = {'legacy': 'Existing policy', 'pi': 'PI / fixed map', 'adaptive': 'PI / learned map'}


def simulate(c, mode, inputs=None, on_row=None, cancelled=None, on_diagnostic=None, disturbance_override=None):
    if c.duration <= 0 or c.capacitance <= 0 or c.referee_period <= 0 or c.window <= 0:
        raise ValueError('duration, capacitance, referee period, and learning window must be positive')
    if not 0 < c.efficiency <= 1 or c.plant_tau < 0:
        raise ValueError('invalid efficiency or plant time constant')
    if mode not in MODES:
        raise ValueError(mode)
    if c.activation_policy != 'scv2':
        raise ValueError("Use activation_policy='scv2'. The threshold_burst and continuous experiments are retired; all algorithms now share the firmware supervisor.")
    if c.learning_observer not in ('strict','weighted'):
        raise ValueError('Unknown learning_observer')
    if c.dt <= 0 or c.dt > .001 or abs(.001 / c.dt - round(.001 / c.dt)) > 1e-6:
        raise ValueError('dt must divide 1 ms and be <= 1 ms')
    rng = np.random.default_rng(c.seed)
    dt, ticks = c.dt, int(round(c.duration / c.dt))
    noise = rng.normal(0, c.adc_noise_counts, (ticks, 3))
    disturbances=disturbance_override if disturbance_override is not None else PowerDisturbance(c) if c.profile=='noisy_linear' or c.load_noise_peak_W or c.measurement_noise_peak_W else None
    weighted=c.learning_observer=='weighted'
    native=c.controller_backend=='native'
    if c.controller_backend not in ('native','python'):raise ValueError('Unknown controller_backend')
    from .native import NativeWeightedLearner, NativeEnergyPI, packet_policy
    pi_class=NativeEnergyPI if native else EnergyPI
    learner_class=NativeWeightedLearner if native and weighted else WeightedLearner if weighted else Learner
    fast, supervisor, policy, pi, learner = FastPath(), Supervisor(c.cap_voltage_guard_V), Scv2Policy(), pi_class(c), learner_class(c)
    a0 = np.array([FW['A_INP'], FW['A_INN']])
    b0 = np.array([FW['B_INP'], FW['B_INN']])
    a, b = learner.coefficients() if mode == 'adaptive' else (a0.copy(), b0.copy())
    cap_j = .5*c.capacitance*c.initial_vcap**2
    energy, referee_energy, current = c.initial_buffer, c.initial_buffer, 0.0
    integrated_cap, cap_anchor_armed = 0.0, c.initial_vcap < 23
    pending = []
    history = deque()
    totals = np.zeros(11 if weighted else 6)
    observer_previous_on=False; observer_previous_direction=1; observer_previous_u=0.
    received_energy, received_at = c.initial_buffer, -1e9
    previous_received_at = None
    controller_budget=50.0; power_received_at=-1e9; budget_seen=False; last_enabled=True
    bus_healthy=True; feedback_available=False; feedback_phase=2; source_available=False
    next_packet = 0.0
    pset, on, limited, transition, hw_limited = 0.0, False, False, False, False
    requested, direction, applied_nominal = 0.0, 1, 0.0
    history.append((0.0, totals.copy()))
    load_avg = deque(maxlen=max(1, round(.002/dt)))
    load_sum = 0.0
    rows, events = [], []
    control_every, log_every = round(.001/dt), max(1, round(.01/dt))
    over_j, empty_s, below_s, tracking_sq, tracking_n = 0.0, 0.0, 0.0, 0.0, 0
    energy_sum, energy_sq = 0.0, 0.0
    minimum_energy = minimum_referee = c.initial_buffer
    first_zero = first_referee_zero = 0.0 if c.initial_buffer <= 0 else None
    referee_empty_s = 0.0
    first_depletion = None
    switching_s=blocked_s=blocked_switching_s=dwell_violation_s=pi_active_s=active_energy_sq=0.0
    voltage_blocked=False; permission=False; charge=discharge=True; pi_active=False
    energy_allowed=True; burst_active=False; energy_wait_s=burst_s=0.0; switching_edges=0; last_on=False
    for k in range(ticks):
        if cancelled is not None and k % control_every == 0 and cancelled():
            raise InterruptedError('Simulation stopped')
        t = k*dt
        values = inputs(t) if inputs is not None else disturbances.sample(t) if c.profile=='noisy_linear' else excitation(t, c)
        vb_true, load_w, budget = values[:3]
        if len(values) not in (3,5,6,7):raise ValueError('Inputs require 3, 5, 6 or 7 values')
        external_energy_available,external_power_available=values[3:5] if len(values)>=5 else (True,True)
        bus_healthy=bool(values[5]) if len(values)>=6 else True
        bus_healthy &= not c.bus_dropout_start<=t<c.bus_dropout_end
        commanded_enabled=bool(values[6]) if len(values)>=7 else True
        if not all(math.isfinite(v) for v in (vb_true,load_w,budget)) or vb_true <= 0:
            raise ValueError('Inputs require finite load/budget and positive Vbus')
        vc_true = math.sqrt(max(0.0, 2*cap_j/c.capacitance))
        physical_noise=0.0 if disturbances is None else float(disturbances.physical[k])
        measurement_noise=0.0 if disturbances is None else float(disturbances.measurement[k])
        if disturbances is not None and (inputs is not None or c.profile!='noisy_linear'):
            load_w+=physical_noise
        il_true = load_w/vb_true
        # Actual sensor errors, then ADC quantization, then current firmware calibration.
        adc_vb = int(clip(round((vb_true*c.bus_gain-FW['B_VBUS'])/FW['A_VBUS']+noise[k,0]), 0, 4095))
        adc_vc = int(clip(round((vc_true-FW['B_VCAP'])/FW['A_VCAP']+noise[k,1]), 0, 4095))
        adc_il = int(clip(round((il_true*c.load_gain+c.load_offset+measurement_noise/vb_true-FW['B_ILOAD'])/FW['A_ILOAD']+noise[k,2]), 0, 4095))
        vb = FW['A_VBUS']*adc_vb+FW['B_VBUS']
        vc = FW['A_VCAP']*adc_vc+FW['B_VCAP']
        il = FW['A_ILOAD']*adc_il+FW['B_ILOAD']
        sample_power = vb*il
        if len(load_avg) == load_avg.maxlen:
            load_sum -= load_avg[0]
        load_avg.append(sample_power)
        load_sum += sample_power
        averaged_load = load_sum/len(load_avg)
        if t >= next_packet-1e-10:
            observed = referee_packet(referee_energy,c)
            energy_packet=external_energy_available and not c.dropout_start<=t<c.dropout_end and bus_healthy
            power_packet=external_power_available and not (c.power_dropout and c.dropout_start<=t<c.dropout_end) and bus_healthy
            if energy_packet or power_packet:
                jitter=c.referee_jitter*math.sin(2.3*t)
                pending.append((t+max(0,c.referee_delay+jitter),observed if energy_packet else None,
                    budget if power_packet else None,commanded_enabled))
            next_packet += c.referee_period
        power_fresh=t-power_received_at<=c.power_timeout
        while pending and pending[0][0] <= t+1e-10:
            arrival, observed,received_budget,enable = pending.pop(0)
            if not bus_healthy:continue
            if received_budget is not None:
                controller_budget=float(received_budget);power_received_at=t;budget_seen=True;power_fresh=True;last_enabled=enable
            if observed is None:continue
            interval = c.referee_period if previous_received_at is None else t-previous_received_at
            was_gap = received_at < -1e8 or t-received_at > .3
            received_energy, received_at, previous_received_at = observed, t, t
            if was_gap:
                learner.anchor = None
            controllable=True; candidate_limited=False
            if mode != 'legacy':
                charge,discharge,bad=supervisor.permits(vb,vc)
                candidate=controller_budget+pi.preview(observed)
                desired=candidate/max(vb,.1)-il
                direction_allowed=charge if desired>0 else discharge if desired<0 else False
                candidate_limited=abs(desired)>min(FW['I_CONV_CLAMP_ABS_A'],vc*FW['I_CAP_CLAMP_ABS_A']/max(vb,.1))
                controllable=bus_healthy and last_enabled and power_fresh and direction_allowed and not supervisor.fault and not supervisor.uvlo
                pi.observation(observed,min(interval,.3),on and permission and not limited and not candidate_limited,controllable=controllable and not policy.will_burst(controller_budget, averaged_load))
                if not controllable and not weighted: learner.anchor=None
            # Controller assumes delay, never receives the simulator's generation timestamp.
            target = t-c.assumed_delay
            snapshot = next((s for ts,s in reversed(history) if ts <= target+1e-10), None)
            if observed <= 2 or observed >= c.buffer_capacity-2 or (c.learning_stop_s is not None and t>=c.learning_stop_s):
                learner.anchor = None
            elif mode == 'adaptive' and bus_healthy and last_enabled and snapshot is not None and ((weighted and power_fresh) or (not weighted and controllable and on and not limited and not candidate_limited)):
                oldg, oldb = learner.gain.copy(), learner.offset.copy()
                changed = learner.observe(target, observed, snapshot)
                if changed:
                    a, b = learner.coefficients()
                    d = direction
                    # Match old DAC drive at the current point, in power units.
                    delta_i = (learner.gain[d]/oldg[d])*(requested-oldb[d])+learner.offset[d]-requested
                    delta_p = vb*delta_i
                    if on and not burst_active:
                        pi.z = clip(pi.z+delta_p,-(c.pi_limit+abs(c.kp)*max(c.target_energy,c.buffer_capacity-c.target_energy)),c.pi_limit+abs(c.kp)*max(c.target_energy,c.buffer_capacity-c.target_energy))
                        pi.trim = clip(pi.trim+delta_p, -c.pi_limit, c.pi_limit)
                    events.append({'time_s': t, 'gain_pos': learner.gain[0], 'gain_neg': learner.gain[1],
                                   'offset_pos_A': learner.offset[0], 'offset_neg_A': learner.offset[1],
                                   'windows_pos': int(learner.windows[0]), 'windows_neg': int(learner.windows[1])})
        fresh = t-received_at <= FW['SCAP_COMMAND_FRESH_TIMEOUT_MS']/1000
        if k % control_every == 0:
            charge, discharge, bad = supervisor.permits(vb, vc)
            packet=packet_policy(bus_healthy,budget_seen,fresh and power_fresh,last_enabled,False,controller_budget)
            feedback_phase=int(packet.phase)
            source_available=bool(packet.active) and not supervisor.fault and not supervisor.uvlo
            feedback_available=source_available and bool(packet.feedback)
            if not feedback_available:
                pi.stale();pi.trim=float(packet.trim)
                learner.anchor=None
            if feedback_available:
                candidate_trim=pi.preview(received_energy)
                pset, permission=policy.step(controller_budget,received_energy,True,
                    averaged_load,fast.direction,charge,discharge,
                    trim=None if mode=='legacy' else candidate_trim)
            else:
                policy.burst=False;policy.state='unseeded'
                pset=float(packet.budget+packet.trim) if source_available else 0.0
                permission=source_available and (charge if fast.direction else discharge)
            burst_active = policy.burst
            energy_allowed = source_available and (not burst_active or policy.state in ('charging','discharging'))
            if burst_active:
                voltage_blocked = source_available and ((policy.state == 'charging' and not charge)
                    or (policy.state == 'discharging' and not discharge))
            else:
                voltage_blocked = source_available and not (charge if fast.direction else discharge)
            if mode != 'legacy':
                pi.suspended = not feedback_available or burst_active or not permission
                if not pi.suspended:
                    pi.trim = candidate_trim
            # Normal source/voltage/burst requests retain SCV2's 50 ms ON / 1 ms
            # OFF dwell. Only fault/UVLO bypass it, as in the actual owner/ISR.
            on = supervisor.switch(permission, t, bad=bad)

        requested, dac, direction, limited, transition = fast.step(pset, vb, vc, il, a, b, dt)
        applied_nominal = (dac-a0[direction])/b0[direction]
        # Hidden plant. ADC calibration errors are distinct from actuator tolerances.
        target_current = c.gains[direction]*applied_nominal+c.offsets[direction]
        target_current += c.curvature*math.tanh(applied_nominal/.4)
        target_current = max(0, target_current) if direction == 0 else min(0, target_current)
        target_current = target_current if on else 0.0
        # Assumed physical current and voltage protection in the averaged converter.
        max_in = min(10.0, 15.0*max(vc_true, .1)/vb_true)
        bounded = clip(target_current, -max_in, max_in)
        if vc_true >= 26.3 and bounded > 0 or vc_true <= 5.26 and bounded < 0:
            bounded = 0.0
        hw_limited = abs(bounded-target_current) > 1e-8
        current += (bounded-current)*(1-math.exp(-dt/max(c.plant_tau, 1e-9)))
        pconv = vb_true*current
        pcap = pconv*c.efficiency if pconv >= 0 else pconv/c.efficiency
        iout = pcap/max(vc_true, .1)
        adc_iop = int(clip(round((max(iout,0)-FW['B_OP'])/FW['A_OP']),0,4095))
        adc_ion = int(clip(round((min(iout,0)-FW['B_ON'])/FW['A_ON']),0,4095))
        iop = FW['A_OP']*adc_iop+FW['B_OP']
        ion = FW['A_ON']*adc_ion+FW['B_ON']
        output_measured = (iop if iop > -ion else ion) if on else 0.0
        pi_active=mode!='legacy' and (charge if direction==0 else discharge) and not burst_active and feedback_available and permission and on and not limited and not supervisor.fault and not supervisor.uvlo
        actual_source = load_w+pconv
        # Hypothesis: referee bucket integrates budget - actual input power, clipped.
        energy = clip(energy+(budget-actual_source)*dt, 0, c.buffer_capacity)
        referee_power=c.referee_power_gain*actual_source+c.referee_power_offset_W
        referee_energy=clip(referee_energy+(budget-referee_power)*dt,0,c.buffer_capacity)
        minimum_energy = min(minimum_energy, energy)
        minimum_referee = min(minimum_referee, referee_energy)
        referee_empty_s += dt if referee_energy <= 0 else 0
        if energy <= 0 and first_zero is None:
            first_zero = (k+1)*dt
        if referee_energy <= 0 and first_referee_zero is None:
            first_referee_zero = (k+1)*dt
        if (energy <= 0 or referee_energy <= 0) and first_depletion is None:
            first_depletion = dict(time_s=(k+1)*dt, load_W=load_w,
                budget_W=budget, source_W=actual_source, vcap_V=vc_true,
                swen=bool(on), energy_fresh=bool(fresh), power_fresh=bool(power_fresh),
                voltage_blocked=bool(voltage_blocked), current_limited=bool(limited or hw_limited))
        cap_j = max(0.0, cap_j+pcap*dt)
        integrated_cap += vc*output_measured*dt
        if vc_true <= 22.9:
            cap_anchor_armed = True
        if cap_anchor_armed and vc_true >= 23:
            integrated_cap = .5*5*23**2
            cap_anchor_armed = False
        # Estimator uses measured quantities and applied DAC, not actual_source/current.
        if on:
            totals[2*direction] += vb*applied_nominal*dt
            totals[2*direction+1] += vb*dt
        totals[4] += (controller_budget-vb*il)*dt
        # Voltage-lock proximity inferred locally; hidden plant limiting is NOT exposed.
        invalid = not on or limited or transition or vc >= 26.15 or vc <= 5.4 or supervisor.fault or supervisor.uvlo
        invalid |= not fresh or not power_fresh
        if weighted:
            # Applied DAC and actual latched DIR/SWEN, never requested current or
            # hidden physical limiting. All wall-time remains in the balance.
            unknown=not feedback_available or adc_il in (0,4095) or adc_vb in (0,4095) or (on and (supervisor.fault or supervisor.uvlo))
            totals[5]+=dt if unknown else 0
            effective_u=applied_nominal if on else 0.
            if on:
                local_limit=min(FW['I_CONV_CLAMP_ABS_A'],vc*FW['I_CAP_CLAMP_ABS_A']/max(vb,.1))
                risk=max(0.,abs(applied_nominal)+c.observer_current_margin_A-local_limit,
                         c.observer_current_margin_A-abs(applied_nominal))
                if vc>=26.15 or vc<=5.4:
                    risk=max(risk,abs(applied_nominal)+c.observer_current_margin_A)
                totals[6]+=vb*risk*dt
                totals[9+direction]+=dt
            if on!=observer_previous_on or ((on or observer_previous_on) and direction!=observer_previous_direction):
                totals[7]+=vb*(abs(effective_u)+abs(observer_previous_u)+c.observer_current_margin_A)*c.observer_switch_uncertainty_s
            totals[8]=abs(budget-vb*il-vb*effective_u)
            observer_previous_on,observer_previous_direction,observer_previous_u=on,direction,effective_u
        else:
            totals[5] += dt if invalid else 0
        if (k+1) % max(1,round(c.observer_snapshot_s/dt)) == 0:
            history.append(((k+1)*dt, totals.copy()))
        while history and history[0][0] < t-max(2.0, c.assumed_delay+1):
            history.popleft()
        switching_s+=dt if on else 0
        switching_edges+=int(on!=last_on); last_on=on
        energy_wait_s+=dt if burst_active and fresh and not energy_allowed else 0
        burst_s+=dt if burst_active else 0
        blocked_s+=dt if voltage_blocked else 0
        blocked_switching_s+=dt if voltage_blocked and on else 0
        if voltage_blocked and on and t-supervisor.changed > FW['SCAP_SWEN_MIN_ON_MS']/1000+dt/2:
            dwell_violation_s += dt
        if pi_active:
            pi_active_s+=dt; active_energy_sq+=(energy-c.target_energy)**2*dt
        over_j += max(0, actual_source-budget)*dt
        empty_s += dt if energy <= 0 else 0
        below_s += dt if energy < 10 else 0
        energy_sum += energy*dt
        energy_sq += (energy-c.target_energy)**2*dt
        if on and not limited and not hw_limited:
            tracking_sq += (actual_source-pset)**2
            tracking_n += 1
        diagnostic_tick=on_diagnostic is not None and c.idle_seconds+1<=t<c.idle_seconds+2
        if k % log_every == 0 or diagnostic_tick:
            row=dict(time_s=t, load_W=load_w, budget_W=budget, source_W=actual_source,
                             pset_W=pset, buffer_J=energy, received_buffer_J=received_energy,
                             pi_active=int(pi_active),pi_z_W=pi.z,voltage_blocked=int(voltage_blocked),
                             energy_allowed=int(energy_allowed),load_filtered_W=averaged_load,
                             charge_allowed=int(charge),discharge_allowed=int(discharge),
                             fresh=int(fresh), power_fresh=int(power_fresh), can_link=int(bus_healthy), feedback_phase=feedback_phase, held_budget_W=controller_budget, swen=int(on), dir_out=int(direction == 0),
                             vbus_V=vb, vcap_V=vc, iload_A=il, iconv_command_A=requested,
                             input_actual_A=current, output_measured_A=output_measured, iop_A=iop, ion_A=ion,
                             adc_iop=adc_iop, adc_ion=adc_ion,
                             pi_trim_W=pi.trim if mode != 'legacy' else 0,
                             offset_pos_A=learner.offset[0], offset_neg_A=learner.offset[1],
                             gain_pos=learner.gain[0], gain_neg=learner.gain[1],
                             windows_pos=int(learner.windows[0]), windows_neg=int(learner.windows[1]),
                             adc_vbus=adc_vb, adc_vcap=adc_vc, adc_iload=adc_il, dac=dac,
                             cap_energy_mJ=int(integrated_cap*1000), limited=int(limited or hw_limited),
                             burst=int(burst_active),
                             load_base_W=load_w-physical_noise, load_noise_W=physical_noise,
                             measurement_noise_W=measurement_noise, load_measured_W=sample_power,
                             referee_power_W=referee_power, referee_bucket_J=referee_energy)
            if weighted:
                row.update(learning_weight=learner.last_weight,learning_sigma_J=learner.last_sigma,
                           learning_observations=learner.accepted)
            if disturbances is not None and hasattr(disturbances,'motion_phase'):
                row['motion_phase']=int(disturbances.motion_phase[k])
                row['motion_direction']=int(disturbances.motion_direction[k])
            if k % log_every == 0:
                rows.append(row)
                if on_row is not None: on_row(row)
            if diagnostic_tick: on_diagnostic(row)
    coverage = [[min(p[0] for p in points), max(p[0] for p in points)] if points else None for points in learner.points]
    summary = dict(mode=mode,target_energy_J=c.target_energy,
                   learning_observer=c.learning_observer,
                   activation_policy=c.activation_policy,
                   policy_revision='scv2-holdover-v2',controller_backend=c.controller_backend,cap_voltage_guard_V=c.cap_voltage_guard_V,
                   energy_wait_s=energy_wait_s,burst_s=burst_s,switching_edges=switching_edges,
                   switching_on_s=switching_s,voltage_blocked_s=blocked_s,
                   switching_while_voltage_blocked_s=blocked_switching_s,voltage_dwell_violation_s=dwell_violation_s,pi_active_s=pi_active_s,
                   controllable_energy_rmse_J=math.sqrt(active_energy_sq/pi_active_s) if pi_active_s else None, mean_buffer_J=energy_sum/c.duration,
                   buffer_rmse_J=math.sqrt(energy_sq/c.duration),
                   excess_input_energy_J=over_j, buffer_empty_s=empty_s, buffer_below_10J_s=below_s,
                   minimum_buffer_J=minimum_energy,minimum_referee_buffer_J=minimum_referee,
                   first_buffer_zero_s=first_zero,first_referee_buffer_zero_s=first_referee_zero,
                   referee_buffer_empty_s=referee_empty_s,first_depletion=first_depletion,
                   buffer_never_zero=first_zero is None and first_referee_zero is None,
                   integration_step_s=dt,
                   source_setpoint_rmse_when_unlimited_W=math.sqrt(tracking_sq/max(1,tracking_n)),
                   accepted_windows=learner.windows.tolist(), rejected_windows=learner.rejected,
                   final_offsets_A=learner.offset.tolist(), final_gains=learner.gain.tolist(),
                   final_ideal_buffer_J=energy, final_referee_bucket_J=referee_energy,
                   recent_window_command_range_A=coverage)
    if weighted:
        summary['observer_diagnostics']=dict(accepted_observations=learner.accepted,
            rejection_reasons=learner.reasons,last_weight=learner.last_weight,
            last_sigma_J=learner.last_sigma,last_residual_J=learner.last_residual,
            information_condition=learner.condition)
    summary['controller_state'] = {
        'format':'scv2-simulator-controller-state-v1','origin':'stm32-controller-model',
        'mode':mode,'learning_active':mode=='adaptive',
        'gains':learner.gain.tolist(),'offsets_A':learner.offset.tolist(),
        'accepted_windows':learner.windows.tolist(),
        'coefficients':dict(zip(('A_INP','B_INP','A_INN','B_INN'),map(float,(a[0],b[0],a[1],b[1]))))}
    if weighted:
        summary['controller_state']['observer_state']=learner.state()
        summary['controller_state']['learning_observer']='weighted'
    return rows, events, summary


def write_csv(path, rows):
    if not rows:
        path.write_text('')
        return
    with path.open('w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_t1(path, rows, mode, fields):
    with path.open('w', encoding='ascii') as file:
        for seq,r in enumerate(rows):
            data = dict.fromkeys(fields, 0)
            io = r['output_measured_A']
            data.update(seq=seq, adc_hz=int(FW['SCAP_ADC_ISR_HZ']), adc_vbus=r['adc_vbus'], adc_vcap=r['adc_vcap'],
                        adc_iload=r['adc_iload'],
                        adc_iop=r['adc_iop'], adc_ion=r['adc_ion'],
                        vc_mV=int(r['vcap_V']*1000), vb_mV=int(r['vbus_V']*1000),
                        il_mA=int(r['iload_A']*1000), iop_mA=int(r['iop_A']*1000), ion_mA=int(r['ion_A']*1000),
                        io_mA=int(io*1000), ic_mA=int(r['iconv_command_A']*1000),
                        pset_W=int(r['pset_W']), dir_out=r['dir_out'], swen_out=r['swen'],
                        mode_out=1, rvsoff_out=1, nsil_out=1, led_out=r['swen'],
                        dac1_ch1=r['dac'], dac1_ch2=r['dac'], dac3_ch1=920,dac3_ch2=3723,
                        mode_req=0, decision=5 if r['fresh'] and r['power_fresh'] else 2,
                        swen_req=int(bool(r['fresh'] and r['power_fresh'])), safe=1,
                        uart_p=int(r['budget_W']), uart_p_valid=1, uart_p_fresh=r['power_fresh'],
                        uart_e=int(r['received_buffer_J']), uart_e_valid=1, uart_e_fresh=r['fresh'],
                        uart_swen_req=int(bool(r['fresh'] and r['power_fresh'])),cap_energy_mJ=r['cap_energy_mJ'], vcap_max_mV=26300)
            file.write('T1,'+','.join(str(int(data[f])) for f in fields)+'\n')


def plots(out, results, cfg):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.edgecolor':'#888888', 'axes.linewidth':.6,
                         'svg.fonttype':'none','figure.facecolor':'white'})
    styles = {'legacy':('#888888','--'), 'pi':('#252525',':'), 'adaptive':('#1F6F5F','-')}
    fig, axes = plt.subplots(4,1,figsize=(11,9),sharex=True)
    first = results['legacy'][0]
    axes[0].plot([r['time_s'] for r in first],[r['load_W'] for r in first],color='#555555',label='Chassis demand')
    axes[0].plot([r['time_s'] for r in first],[r['budget_W'] for r in first],color='#555555',ls='--',label='Budget')
    axes[0].legend(frameon=False,ncol=2,loc='upper right')
    for mode,(rows,events,summary) in results.items():
        t = [r['time_s'] for r in rows]
        color,ls = styles[mode]
        axes[1].plot(t,[r['buffer_J'] for r in rows],color=color,ls=ls,label=LABELS[mode],lw=1.2)
        # Show actual source power without averaging away peaks.
        axes[2].plot(t,[r['source_W'] for r in rows],color=color,ls=ls,lw=.8)
    rows = results['adaptive'][0]
    t = [r['time_s'] for r in rows]
    axes[3].plot(t,[r['offset_pos_A'] for r in rows],color='#1F6F5F',label='Estimated charge offset')
    axes[3].plot(t,[r['offset_neg_A'] for r in rows],color='#1F6F5F',ls='--',label='Estimated discharge offset')
    axes[3].axhline(cfg.offsets[0],color='#777777',ls=':',lw=.8)
    axes[3].axhline(cfg.offsets[1],color='#777777',ls=':',lw=.8)
    axes[3].legend(frameon=False,ncol=2,loc='best')
    axes[1].legend(frameon=False,ncol=3,loc='upper right')
    axes[1].axhline(cfg.target_energy,color='#aaaaaa',lw=.6)
    axes[1].set_ylim(-2,70)
    for ax,label in zip(axes,['Demand (W)','Ideal buffer (J)','Source power (W)','Plant offset (A)']):
        ax.set_ylabel(label)
        ax.grid(axis='y',color='#eeeeee',lw=.5)
        if cfg.dropout_start < cfg.duration:
            ax.axvspan(cfg.dropout_start+cfg.referee_delay,min(cfg.duration,cfg.dropout_end+cfg.referee_delay),color='#C84B31',alpha=.09)
    axes[-1].set_xlabel('Simulation time (s)')
    fig.suptitle('SCV2 control and calibration under the same simulated load',x=.12,ha='left',fontsize=14)
    fig.text(.12,.935,f'{cfg.profile}; seed {cfg.seed}; step {cfg.dt*1000:g} ms; red shading: energy delivery outage',fontsize=10,color='#555555')
    fig.text(.12,.015,'Synthetic averaged plant, not hardware validation. Dotted offset references are injected plant offsets; sensor error can bias estimates.',fontsize=8)
    fig.subplots_adjust(top=.9,bottom=.08,left=.12,right=.98,hspace=.18)
    for suffix in ('png','svg'):
        fig.savefig(out/f'comparison.{suffix}',dpi=180)
    plt.close(fig)


def disturbance_plot(out,cfg):
    """Physics-rate evidence: do not infer a 1 kHz waveform from 100 Hz T1 plots."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def read(name):
        with (out/name).open(newline='') as file:
            rows=list(csv.DictReader(file))
        return {key:np.array([float(r[key]) for r in rows]) for key in rows[0]}
    path=out/'adaptive_highrate.csv'
    if not path.exists() or path.stat().st_size==0: return
    detail=read(path.name); context=read('adaptive.csv')
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.edgecolor':'#888888','axes.linewidth':.6,'svg.fonttype':'none'})
    fig,axes=plt.subplots(4,1,figsize=(11,10))
    axes[0].plot(context['time_s'],context['load_base_W'],color='#333333',lw=1.2)
    axes[0].set(xlabel='Simulation time (s)',ylabel='Load envelope (W)',ylim=(-130,330))
    axes[0].set_title(f'Envelope limits: {cfg.load_min_W:g} to {cfg.load_max_W:g} W; slew limit {cfg.load_slew_W_per_s:g} W/s',loc='left',fontsize=11)
    start=cfg.idle_seconds+1
    mask=detail['time_s']<start+.25
    for key,label,color,ls in [('load_base_W','Envelope','#222222','--'),('load_W','Actual load','#888888','-'),('load_measured_W','Measured load','#1F6F5F',':')]:
        axes[1].plot(detail['time_s'][mask]-start,detail[key][mask],label=label,color=color,ls=ls,lw=1)
    axes[1].set(xlabel=f'Time after {start:g} s (s)',ylabel='Power (W)')
    axes[1].legend(frameon=False,ncol=3,loc='lower right')
    axes[1].set_title('Resolved load and measurement signals during active demand',loc='left',fontsize=11)
    mask=detail['time_s']<start+.02
    for key,label,color,ls in [('load_noise_W','Physical noise','#777777','--'),('measurement_noise_W','Measurement noise','#1F6F5F','-')]:
        axes[2].plot((detail['time_s'][mask]-start)*1000,detail[key][mask],color=color,ls=ls,label=label,lw=1)
        x=detail[key]; window=np.hanning(len(x))
        psd=abs(np.fft.rfft((x-x.mean())*window))**2/(1/cfg.dt*np.sum(window**2))
        psd[1:-1]*=2
        frequency=np.fft.rfftfreq(len(x),cfg.dt)
        axes[3].semilogy(frequency,np.maximum(psd,1e-10),color=color,ls=ls,lw=1)
    axes[2].legend(frameon=False,ncol=2,loc='upper right')
    axes[2].set(xlabel=f'Time after {start:g} s (ms)',ylabel='Noise (W)',ylim=(-55,65))
    axes[3].set(xlabel='Frequency (Hz)',ylabel='PSD (W^2/Hz, log)',xlim=(0,1400),ylim=(1e-8,100))
    axes[3].axvspan(cfg.noise_low_Hz,cfg.noise_high_Hz,color='#777777',alpha=.07)
    axes[3].set_title('Independent multisine phases; shaded region is the injected noise band',loc='left',fontsize=11)
    for ax in axes: ax.grid(axis='y',color='#eeeeee',lw=.5)
    fig.suptitle('Separate load dynamics and measurement noise',x=.12,ha='left',fontsize=15)
    fig.text(.12,.94,f'Synthetic {cfg.load_pattern} load; {1/cfg.dt:g} samples/s; seed {cfg.seed}; active noise bounds {cfg.load_noise_peak_W:g}/{cfg.measurement_noise_peak_W:g} W',color='#555555',fontsize=10)
    fig.text(.12,.018,f'Target filter corner {cfg.load_bandwidth_Hz:g} Hz; additional noise bypasses the slew limiter. Carrier band and finite-window PSD are distinct.',fontsize=8)
    fig.subplots_adjust(top=.90,bottom=.08,left=.12,right=.98,hspace=.62)
    for suffix in ('png','svg'): fig.savefig(out/f'disturbance.{suffix}',dpi=180)
    plt.close(fig)
    report=out/'report.html'
    if report.exists():
        body=report.read_text(encoding='utf-8')
        if 'disturbance.png' not in body:
            report.write_text(body+'<h2>Resolved disturbance signals</h2><img src="disturbance.png" alt="Load slew, physical noise and sensor noise at the physics sample rate"><p><a href="adaptive_highrate.csv">Physics-rate CSV</a></p>',encoding='utf-8')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path)
    p.add_argument('--output',type=Path,default=ROOT/'simulation/results/default')
    p.add_argument('--duration',type=float)
    p.add_argument('--dt',type=float)
    p.add_argument('--learn-gain',action='store_true')
    p.add_argument('--dashboard',type=Path,default=ROOT.parent/'scv2-dashboard/src/scv2_dashboard.py')
    args=p.parse_args()
    cfg=Config(**json.loads(args.config.read_text())) if args.config else Config()
    if args.duration is not None: cfg.duration=args.duration
    if args.dt is not None: cfg.dt=args.dt
    if args.learn_gain: cfg.learn_gain=True
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    (out/'config.json').write_text(json.dumps(asdict(cfg),indent=2))
    manifest = source_manifest()
    if args.dashboard.exists():
        import hashlib
        manifest['dashboard:'+str(args.dashboard)] = hashlib.sha256(args.dashboard.read_bytes()).hexdigest()
    (out/'source_manifest.json').write_text(json.dumps(manifest,indent=2))
    fields=dashboard_contract(args.dashboard) if args.dashboard.exists() else None
    results={}
    for mode in MODES:
        diagnostic=[]
        results[mode]=simulate(cfg,mode,on_diagnostic=diagnostic.append if cfg.profile=='noisy_linear' else None)
        if diagnostic: write_csv(out/f'{mode}_highrate.csv',diagnostic)
        rows,events,summary=results[mode]
        write_csv(out/f'{mode}.csv',rows)
        write_csv(out/f'{mode}_learning.csv',events)
        if fields and mode == 'legacy': write_t1(out/'legacy.t1',rows,mode,fields)
        print(json.dumps(summary),flush=True)
    summaries=[v[2] for v in results.values()]
    (out/'summary.json').write_text(json.dumps(summaries,indent=2))
    plots(out,results,cfg)
    table=''.join('<tr><td>'+LABELS[s['mode']]+'</td>'+''.join(f'<td>{s[k]:.2f}</td>' for k in ('mean_buffer_J','excess_input_energy_J','buffer_below_10J_s','source_setpoint_rmse_when_unlimited_W'))+'</tr>' for s in summaries)
    (out/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>SCV2 simulation</title>
<style>body{font:16px system-ui;max-width:1100px;margin:40px auto;color:#222;padding:0 20px}img{width:100%}table{border-collapse:collapse;width:100%}th,td{padding:12px;text-align:right;border-bottom:1px solid #ddd}th:first-child,td:first-child{text-align:left}a{color:#1f6f5f}</style>
<h1>SCV2 control and learning simulation</h1><p>Synthetic averaged plant. This compares the existing external-UART policy, PI alone, and PI-assisted identification folded into the existing affine DAC maps. Firmware sources are unchanged.</p>
<img src="comparison.png" alt="Matched control trajectories"><table><tr><th>Controller</th><th>Mean ideal buffer (J)</th><th>Excess input energy (J)</th><th>Below 10 J (s)</th><th>Unlimited tracking RMSE (W)</th></tr>'''+table+'''</table><p>Excess input energy integrates max(source power minus budget, 0); it is not a referee penalty calculation. Tracking RMSE excludes disabled or saturated operation, so compare it alongside the buffer metrics. The ideal buffer integrates the unbiased physical power balance. Independent referee errors affect reported feedback; see referee_bucket_J and received_buffer_J in the CSV. One deterministic scenario/seed, no confidence intervals.</p><p>Download <a href="config.json">assumptions</a>, <a href="summary.json">metrics</a>, <a href="adaptive.csv">adaptive data</a>, <a href="comparison.svg">vector figure</a>, or <a href="source_manifest.json">firmware hashes</a>. See the simulation README for model boundaries and replay instructions.</p>''',encoding='utf-8')

    if cfg.profile=='noisy_linear': disturbance_plot(out,cfg)


if __name__=='__main__':
    main()
