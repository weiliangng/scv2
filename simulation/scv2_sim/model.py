"""SCV2 averaged electrical model. No hardware I/O; SI units throughout.

The fast command algebra is a Python port, not execution of the MCU binary.
Plant/referee parameters are hypotheses, deliberately separate from firmware.
"""
from __future__ import annotations

import ast
import hashlib
import math
import re
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def constants(root=ROOT):
    """Read numeric firmware constants; fail rather than silently drift."""
    if not (root / 'Core/Inc/app_constants.h').exists():
        import json
        return json.loads(Path(__file__).with_name('firmware_constants.json').read_text())
    text = (root / 'Core/Inc/app_constants.h').read_text()
    result = {}
    for name, value in re.findall(r'^#define\s+(\w+)\s+([^\n]+)', text, re.M):
        value = re.sub(r'(?<=\d)[fFuUlL]+\b', '', value.split('//')[0].strip())
        if re.fullmatch(r'[\d\s.()+*/-]+', value):
            result[name] = float(eval(value, {'__builtins__': {}}, {}))
    source = (root / 'Core/Src/app_constants.c').read_text()
    for name, value in re.findall(r'static const float DEFAULT_(\w+)\s*=\s*([^;]+);', source):
        value = re.sub(r'(?<=\d)f\b', '', value)
        result[name] = float(eval(value, {'__builtins__': {}}, {}))
    return result


FW = constants()


def clip(x, low, high):
    return min(high, max(low, x))


@dataclass
class Config:
    controller_backend: str = 'native'  # shared STM32 C PI/weighted learner
    bus_dropout_start: float = 1e9
    bus_dropout_end: float = 1e9+1
    duration: float = 120.0
    dt: float = 0.001  # reduced-rate study; 20 us available for short checks
    seed: int = 7
    capacitance: float = 5.0
    initial_vcap: float = 15.0
    initial_buffer: float = 30.0
    buffer_capacity: float = 60.0
    efficiency: float = 0.95
    plant_tau: float = 0.00015  # assumed averaged response, NOT measured
    gains: tuple = (1.0, 1.0)  # positive/negative direction
    offsets: tuple = (0.45, -0.35)
    curvature: float = 0.0
    load_gain: float = 1.0
    load_offset: float = 0.0
    bus_gain: float = 1.0
    adc_noise_counts: float = 0.15
    # Independent affine errors in the referee power/energy reporting chain.
    referee_power_gain: float = 1.0
    referee_power_offset_W: float = 0.0
    referee_energy_gain: float = 1.0
    referee_energy_offset_J: float = 0.0
    load_pattern: str = 'alternating'
    load_start_high: bool = False
    load_frequency_Hz: float = 1.0
    load_chirp_end_Hz: float = 10.0
    load_target_hold_s: float = 0.5
    load_dwell_jitter: float = 0.0
    load_amplitude_W: float | None = None
    load_noise_kind: str = 'multisine'
    measurement_noise_kind: str = 'multisine'
    noise_tone_Hz: float = 1000.0
    load_min_W: float = -100.0
    load_max_W: float = 300.0
    load_slew_W_per_s: float = 2000.0
    load_bandwidth_Hz: float = 10.0  # first-order target filter corner
    load_noise_peak_W: float = 0.0
    measurement_noise_peak_W: float = 0.0
    noise_low_Hz: float = 100.0
    noise_high_Hz: float = 1000.0
    idle_seconds: float = 16.0
    active_seconds: float = 4.0
    noise_idle_scale: float = 0.1
    referee_period: float = 0.1
    referee_delay: float = 0.1
    assumed_delay: float = 0.1
    referee_jitter: float = 0.0
    referee_quantum: float = 1.0
    dropout_start: float = 70.0
    dropout_end: float = 72.0
    power_dropout: bool = False  # also lose budget; then request SWEN off
    power_timeout: float = 0.3
    target_energy: float = 30.0
    activation_policy: str = 'scv2'  # common firmware supervisor for every algorithm
    cap_voltage_guard_V: float = 0.0  # optional simulation headroom; common to all modes
    kp: float = 1.0  # W/J
    ki: float = 0.4  # W/(J s)
    pi_limit: float = 25.0
    observer_snapshot_s: float = 0.01
    window: float = 0.6
    learning_observer: str = 'weighted'  # same observer as the STM32; strict remains a reference
    observer_sensor_rms_W: float = 20.0
    observer_noise_correlation_s: float = 0.002
    observer_delay_uncertainty_s: float = 0.012
    observer_switch_uncertainty_s: float = 0.0002
    observer_current_margin_A: float = 1.0
    observer_max_sigma_A: float = 0.5
    observer_min_on_s: float = 0.05
    learning_rate: float = 0.2
    max_offset: float = 1.5
    max_offset_step: float = 0.05
    learn_gain: bool = False
    gain_excitation_std: float = 0.6
    profile: str = 'idle_spikes'
    manual_load: float = 25.0
    manual_budget: float = 80.0
    manual_bus: float = 24.0
    initial_learned_gains: tuple = (1.0, 1.0)
    initial_learned_offsets: tuple = (0.0, 0.0)
    initial_observer_state: dict | None = None
    learning_stop_s: float | None = None  # validation comparator: hold map after this time


def excitation(t, cfg):
    """Shared exogenous input for every controller; no controller-dependent load."""
    budget = 80.0
    bus = 24.0 - 0.3 * math.sin(t / 31)
    if cfg.profile == 'manual':
        return cfg.manual_bus, cfg.manual_load, cfg.manual_budget
    if cfg.profile == 'identification':
        # Deliberately varied synthetic commissioning profile, not an idle robot.
        levels = (35.0, 55.0, 20.0, 65.0, 150.0, 200.0, 115.0, 175.0)
        load = levels[int(t / 3) % len(levels)]
    elif cfg.profile == 'constant':
        load = 35.0
    elif cfg.profile == 'low_energy_start':
        load = 220.0 if t < 6 else 25.0
    elif cfg.profile == 'idle_spikes':
        phase = t % 25
        load = 25.0 if phase < 18 or phase >= 21 else 220.0
        if 21 <= phase < 22:
            load = 110.0
    else:
        raise ValueError('Unknown load profile: '+cfg.profile)
    return bus, load, budget


class PowerDisturbance:
    """Precomputed exogenous signals; never gives plant truth to the learner.

    A 10 Hz one-pole filter acts on the target before a 2000 W/s limiter.
    Physical and measurement noise have independent seeded multisine phases.
    The slower envelope is bounded; added noise can exceed its stated range.
    """
    def __init__(self,cfg):
        self.cfg=cfg
        peaks=(cfg.load_noise_peak_W,cfg.measurement_noise_peak_W)
        if min(peaks)<0 or not 0<=cfg.noise_idle_scale<=1:
            raise ValueError('Noise peaks must be nonnegative and idle noise scale in [0,1]')
        if any(peaks) and (not 0<cfg.noise_low_Hz<=cfg.noise_high_Hz or cfg.dt*cfg.noise_high_Hz>.1+1e-10):
            raise ValueError('Resolve noise with at least 10 samples/cycle: use dt <= 0.0001 for 1 kHz')
        if cfg.load_min_W>=cfg.load_max_W or cfg.load_slew_W_per_s<=0 or cfg.load_bandwidth_Hz<=0:
            raise ValueError('Invalid load envelope, slew rate or filter corner')
        if cfg.idle_seconds<0 or cfg.active_seconds<=0:
            raise ValueError('Idle duration must be nonnegative; active duration positive')
        count=int(round(cfg.duration/cfg.dt))
        self.times=np.arange(count)*cfg.dt
        cycle=cfg.idle_seconds+cfg.active_seconds
        phase=np.mod(self.times,cycle)
        active=phase>=cfg.idle_seconds
        scale=np.where(active,1.0,cfg.noise_idle_scale) if cfg.profile=='noisy_linear' else np.ones(count)
        self.physical=self._noise(cfg.load_noise_peak_W,cfg.seed+101,cfg.load_noise_kind)*scale
        self.measurement=self._noise(cfg.measurement_noise_peak_W,cfg.seed+202,cfg.measurement_noise_kind)*scale
        self.base=np.full(count,float(cfg.manual_load),dtype=float)
        if cfg.profile=='noisy_linear':
            elapsed=np.maximum(0,phase-cfg.idle_seconds)
            center=(cfg.load_min_W+cfg.load_max_W)/2
            amplitude=(cfg.load_max_W-cfg.load_min_W)/2 if cfg.load_amplitude_W is None else cfg.load_amplitude_W
            if amplitude<0 or amplitude>(cfg.load_max_W-cfg.load_min_W)/2:
                raise ValueError('Load amplitude must fit inside the envelope')
            if min(cfg.load_frequency_Hz,cfg.load_chirp_end_Hz,cfg.load_target_hold_s)<=0:
                raise ValueError('Load frequencies and target hold must be positive')
            if cfg.load_pattern=='alternating':
                index=np.floor(elapsed/(cfg.active_seconds/4)).astype(int)
                motion=np.where((index%2==0)^cfg.load_start_high,cfg.load_min_W,cfg.load_max_W)
            elif cfg.load_pattern=='triangle':
                q=np.mod(elapsed*cfg.load_frequency_Hz,1)
                motion=center+amplitude*(1-4*np.abs(q-.5))
            elif cfg.load_pattern=='sine':
                motion=center+amplitude*np.sin(2*math.pi*cfg.load_frequency_Hz*elapsed)
            elif cfg.load_pattern=='chirp':
                phase_cycles=cfg.load_frequency_Hz*elapsed+(cfg.load_chirp_end_Hz-cfg.load_frequency_Hz)*elapsed**2/(2*cfg.active_seconds)
                motion=center+amplitude*np.sin(2*math.pi*phase_cycles)
            elif cfg.load_pattern=='random_steps':
                # Use the absolute held-target index so successive activity bouts differ.
                if not 0<=cfg.load_dwell_jitter<1: raise ValueError('Dwell jitter must be in [0,1)')
                rng=np.random.default_rng(cfg.seed+303)
                edges=[0.0]; levels=[]
                while edges[-1]<=cfg.duration:
                    levels.append(rng.uniform(cfg.load_min_W,cfg.load_max_W))
                    edges.append(edges[-1]+cfg.load_target_hold_s*rng.uniform(1-cfg.load_dwell_jitter,1+cfg.load_dwell_jitter))
                index=np.searchsorted(edges,self.times,side='right')-1
                motion=np.array(levels)[index]
            elif cfg.load_pattern=='acceleration_brake':
                q=elapsed/cfg.active_seconds
                motion=np.select([q<.15,q<.5,q<.65,q<.85],
                                 [cfg.manual_load,cfg.load_max_W,center,cfg.load_min_W],default=cfg.manual_load)
            elif cfg.load_pattern=='startup_reversals':
                # One full forward/back cycle per active_seconds; travel sign is
                # independent of electrical power sign. Braking is regenerative.
                half=cfg.active_seconds/2
                leg=np.floor(elapsed/half).astype(int)
                q=np.mod(elapsed,half)/half
                self.motion_phase=np.select([q<.28,q<.44,q<.8],[1,2,3],default=4)
                self.motion_direction=np.where(leg%2==0,1,-1)
                cruise=cfg.load_min_W+(cfg.load_max_W-cfg.load_min_W)*np.take([.55,.65],leg%2)
                motion=np.select([q<.28,q<.44,q<.8],
                                 [cfg.load_max_W,cruise,cfg.load_min_W],default=cfg.manual_load)
                self.motion_phase=np.where(active,self.motion_phase,0)
                self.motion_direction=np.where(active,self.motion_direction,0)
            elif cfg.load_pattern=='near_budget':
                motion=np.clip(cfg.manual_budget+min(amplitude,20)*np.sin(2*math.pi*cfg.load_frequency_Hz*elapsed),cfg.load_min_W,cfg.load_max_W)
            else:
                raise ValueError('Unknown load pattern: '+cfg.load_pattern)
            target=np.where(active,motion,clip(cfg.manual_load,cfg.load_min_W,cfg.load_max_W))
            alpha=1-math.exp(-2*math.pi*cfg.load_bandwidth_Hz*cfg.dt)
            filtered=base=clip(cfg.manual_load,cfg.load_min_W,cfg.load_max_W)
            for k,value in enumerate(target):
                filtered+=(float(value)-filtered)*alpha
                base+=clip(filtered-base,-cfg.load_slew_W_per_s*cfg.dt,cfg.load_slew_W_per_s*cfg.dt)
                self.base[k]=base

    def _noise(self,peak,seed,kind):
        if kind not in ('multisine','bandlimited','tone'): raise ValueError('Unknown noise kind: '+kind)
        if not peak: return np.zeros(len(self.times))
        rng=np.random.default_rng(seed)
        if kind=='tone':
            frequency=self.cfg.noise_tone_Hz
            if not self.cfg.noise_low_Hz<=frequency<=self.cfg.noise_high_Hz:
                raise ValueError('Noise tone must lie inside the configured noise band')
            return peak*np.sin(2*math.pi*frequency*self.times+rng.uniform(0,2*math.pi))
        if kind=='bandlimited':
            # FFT-filtered independent Gaussian draws, normalized over this finite run.
            # Padding is not required: the synthesized realization is explicitly periodic
            # over the complete simulation duration, not every one-second block.
            values=rng.normal(size=len(self.times))
            spectrum=np.fft.rfft(values)
            frequencies=np.fft.rfftfreq(len(values),self.cfg.dt)
            band=(frequencies>=self.cfg.noise_low_Hz)&(frequencies<=self.cfg.noise_high_Hz)
            if not np.any(band): raise ValueError('Run is too short to resolve the requested noise band')
            spectrum[~band]=0
            values=np.fft.irfft(spectrum,n=len(values))
            return values*(peak/max(float(np.max(abs(values))),1e-15))
        # Integer-Hz tones repeat after 1 s. Include the requested upper band edge.
        low,high=math.ceil(self.cfg.noise_low_Hz),math.floor(self.cfg.noise_high_Hz)
        if high<low: raise ValueError('Noise band must contain an integer frequency')
        choices=np.arange(low,high+1)
        frequencies=np.unique(np.append(rng.choice(choices,min(31,len(choices)),replace=False),high))
        phases=rng.uniform(0,2*math.pi,len(frequencies))
        reference_time=np.arange(50000)/50000
        reference=np.zeros(50000); values=np.zeros(len(self.times))
        for f,phase in zip(frequencies,phases):
            reference+=np.sin(2*math.pi*f*reference_time+phase)
            values+=np.sin(2*math.pi*f*self.times+phase)
        # Reference-grid peak plus a derivative bound covers intersample extrema.
        bound=float(np.max(np.abs(reference)))+2*math.pi*float(np.sum(frequencies))/100000
        return values*(peak/bound)

    def sample(self,t):
        k=min(len(self.times)-1,max(0,round(t/self.cfg.dt)))
        return self.cfg.manual_bus,float(self.base[k]+self.physical[k]),self.cfg.manual_budget


def referee_packet(energy,cfg):
    value=clip(cfg.referee_energy_gain*energy+cfg.referee_energy_offset_J,0,cfg.buffer_capacity)
    return clip(round(value/cfg.referee_quantum)*cfg.referee_quantum if cfg.referee_quantum else value,0,cfg.buffer_capacity)


@dataclass
class FastPath:
    direction: int = 0
    direction_elapsed: float = 1.0

    def step(self, pset, vb, vc, iload, a, b, dt):
        raw = pset / max(vb, FW['A_VBUS']) - iload
        limit = min(FW['I_CONV_CLAMP_ABS_A'], vc * FW['I_CAP_CLAMP_ABS_A'] / vb) if vb > 0 and vc > 0 else FW['I_CONV_CLAMP_ABS_A']
        current = clip(raw, -limit, limit)
        limited = abs(current - raw) > 1e-8
        self.direction_elapsed += dt
        desired = int(current > 0)
        transition = desired != self.direction
        if transition:
            if self.direction_elapsed + 1e-12 >= FW['SCAP_DIR_MIN_TRANSITION_ISR_CYCLES'] / FW['SCAP_ADC_ISR_HZ']:
                self.direction = desired
                self.direction_elapsed = 0.0
            else:
                current = 0.0
        d = 0 if self.direction else 1
        dac_float = a[d] + b[d] * current
        dac = int(clip(dac_float, 0, 4095))  # C casts truncate toward zero
        limited |= not 0 <= dac_float <= 4095
        return current, dac, d, limited, transition


class Supervisor:
    def __init__(self,cap_guard=0.0):
        if not math.isfinite(cap_guard) or not 0<=cap_guard<5:
            raise ValueError('Cap voltage guard must be finite and in [0,5) V')
        self.cap_guard=cap_guard
        self.on = False
        self.changed = 0.0
        self.charge_lock = False
        self.discharge_lock = False
        self.uvlo = False
        self.fault = False
        self.healthy_since = None

    def permits(self, vb, vc):
        bad = vb >= FW['SCAP_VBUS_OVP_V'] or vc >= FW['SCAP_VCAP_OVP_V']
        if bad:
            self.fault, self.healthy_since = True, None
        self.uvlo = vb < FW['SCAP_UVLO_EXIT_V'] if self.uvlo else vb <= FW['SCAP_UVLO_ENTER_V']
        top = FW['SCAP_VCAP_MAX_V']-self.cap_guard
        low = FW['SCAP_VCAP_MAX_V']*FW['SCAP_VCAP_LOW_RATIO']+self.cap_guard
        h = FW['SCAP_VCAP_HYSTERESIS_V']
        self.charge_lock = vc > top - h if self.charge_lock else vc >= top
        self.discharge_lock = vc < low + h if self.discharge_lock else vc <= low
        return not self.charge_lock, not self.discharge_lock, bad

    def switch(self, request, t, bad=False, force_off=False):
        if self.fault and not bad:
            if self.healthy_since is None:
                self.healthy_since = t
            if t - self.healthy_since >= FW['SCAP_FAULT_RECOVERY_MS'] / 1000:
                self.fault = False
        force_off |= self.uvlo or self.fault
        if force_off:
            if self.on:
                self.changed = t
            self.on = False
        elif request != self.on:
            minimum = FW['SCAP_SWEN_MIN_ON_MS' if self.on else 'SCAP_SWEN_MIN_OFF_MS'] / 1000
            if t - self.changed >= minimum - 1e-10:
                self.on, self.changed = request, t
        return self.on


class Scv2Policy:
    """Port of ScapPowerPolicy_Step, shared by legacy, PI and adaptive.

    trim=None keeps firmware margins; a bounded trim replaces ONLY those
    continuous-mode margins. Burst thresholds and state transitions are identical.
    """
    def __init__(self):
        self.burst = False
        self.state = 'unseeded'

    def will_burst(self, budget, load_power):
        delta = abs(budget - load_power)
        return delta < FW['SCAP_LP_BURST_EXIT_DELTA_W'] if self.burst else delta <= FW['SCAP_LP_BURST_ENTER_DELTA_W']

    def step(self, budget, energy, fresh, load_power, direction, charge, discharge, trim=None):
        if not fresh:
            self.burst, self.state = False, 'unseeded'
            return 0.0, False
        self.burst = self.will_burst(budget, load_power)
        if self.burst:
            low, high = FW['SCAP_BURST_ENERGY_LOW_J'], FW['SCAP_BURST_ENERGY_HIGH_J']
            s = self.state
            if s == 'unseeded':
                s = 'charging' if energy >= high else 'discharging' if energy <= low else s
            elif s == 'charging' and energy <= low:
                s = 'after_charge'
            elif s == 'after_charge':
                s = 'charging' if energy >= high else 'discharging' if energy <= FW['SCAP_BURST_ENERGY_LOW_EXTREME_J'] else s
            elif s == 'discharging' and energy >= high:
                s = 'after_discharge'
            elif s == 'after_discharge':
                s = 'discharging' if energy <= low else 'charging' if energy >= FW['SCAP_BURST_ENERGY_HIGH_EXTREME_J'] else s
            self.state = s
            if s == 'charging':
                return load_power + FW['SCAP_LP_BURST_POWER_W'], charge
            if s == 'discharging':
                return load_power - FW['SCAP_LP_BURST_POWER_W'], discharge
            return load_power, False
        if trim is not None:
            # Never neutralize the candidate at a voltage lock: the fast path
            # must still be able to reverse DIR while switching is disabled.
            return budget + trim, (charge if direction else discharge)
        if direction and charge:
            return budget + FW['SCAP_POWER_HYSTERESIS'] * (1 if energy > FW['SCAP_ENERGY_CHARGE_J'] else -2), True
        if not direction and discharge:
            return budget + FW['SCAP_POWER_HYSTERESIS'] * (-1 if energy < FW['SCAP_ENERGY_DISCHARGE_J'] else 2), True
        return budget, False


# Compatibility for callers testing the original margins; one policy implementation.
LegacyPolicy = Scv2Policy


class EnergyPI:
    def __init__(self, cfg):
        self.cfg, self.z, self.trim = cfg, 0.0, 0.0
        self.was_stale = True
        self.suspended = False

    def preview(self,energy):
        return clip(self.cfg.kp*(energy-self.cfg.target_energy)+self.z,-self.cfg.pi_limit,self.cfg.pi_limit)

    def observation(self, energy, dt, enabled, controllable=True):
        c = self.cfg
        error = energy - c.target_energy
        if not controllable:
            self.suspended=True
            return
        self.suspended=False
        recovered=self.was_stale
        if self.was_stale:
            self.z = self.trim - c.kp * error
            self.was_stale = False
        trial = self.z + c.ki * error * dt
        # Conditional integration: no accumulation behind known actuation limits.
        # Unlike identification, PI must still drive inward from a clipped E rail.
        if enabled and not recovered and abs(c.kp * error + trial) <= c.pi_limit:
            self.z = trial
        self.trim = clip(c.kp * error + self.z, -c.pi_limit, c.pi_limit)

    def stale(self):
        self.was_stale = True
        # The common UART-style source resolver requests SWEN off on stale
        # energy OR power. Hold trim; re-anchor PI on the next usable packet.


class Learner:
    """Integrated energy identification assisted by PI excitation/regulation.

    Learn effective forward map Iin = gain * u_DAC + offset per direction.
    Invert it into existing A/B coefficients. No plant truth reaches this class.
    Offset-only is default. Optional slope updates require spread of accepted
    window means; normalisation and projection are not a stability proof.
    """
    def __init__(self, cfg):
        self.cfg = cfg
        self.gain = np.array(cfg.initial_learned_gains, dtype=float)
        self.offset = np.array(cfg.initial_learned_offsets, dtype=float)
        if self.gain.shape != (2,) or self.offset.shape != (2,) or not np.all(np.isfinite(self.gain)) or not np.all(np.isfinite(self.offset)):
            raise ValueError('Calibration requires two finite gains and offsets')
        if np.any(self.gain < .8) or np.any(self.gain > 1.2) or np.any(abs(self.offset) > cfg.max_offset):
            raise ValueError('Calibration exceeds learner bounds')
        self.windows = np.zeros(2, dtype=int)
        self.points = [deque(maxlen=32), deque(maxlen=32)]
        self.anchor = None
        self.rejected = 0

    def coefficients(self):
        a0 = np.array([FW['A_INP'], FW['A_INN']])
        b0 = np.array([FW['B_INP'], FW['B_INN']])
        return a0 - b0 * self.offset / self.gain, b0 / self.gain

    def observe(self, time, energy, totals):
        # totals: integral(V*u) and integral(V) for each direction,
        # integral(Pbudget - V*Iload_measured), invalid-duration.
        if self.anchor is None:
            self.anchor = time, energy, totals.copy()
            return False
        t0, e0, s0 = self.anchor
        if time - t0 < self.cfg.window - 1e-8:
            return False
        self.anchor = time, energy, totals.copy()
        delta = totals - s0
        if delta[5] > 1e-8 or not (2 < min(e0, energy) and max(e0, energy) < self.cfg.buffer_capacity - 2):
            self.rejected += 1
            return False
        # Reject mixed-direction windows; assign no spike error to idle coefficients.
        active = [d for d in (0, 1) if delta[2*d+1] > 1e-6]
        if len(active) != 1:
            self.rejected += 1
            return False
        d = active[0]
        h_u, h_v = delta[2*d:2*d+2]
        x = h_u / h_v
        y = (delta[4] - (energy - e0)) / h_v
        self.points[d].append((x, y))
        before = self.offset[d]
        error = y - (self.gain[d] * x + self.offset[d])
        self.offset[d] = clip(before + clip(self.cfg.learning_rate * error,
                                            -self.cfg.max_offset_step, self.cfg.max_offset_step),
                              -self.cfg.max_offset, self.cfg.max_offset)
        if self.cfg.learn_gain and len(self.points[d]) >= 6:
            xs, ys = np.array(self.points[d]).T
            if np.std(xs) >= self.cfg.gain_excitation_std:
                slope = np.dot(xs-xs.mean(), ys-ys.mean()) / np.dot(xs-xs.mean(), xs-xs.mean())
                self.gain[d] = clip(self.gain[d] + clip(0.05*(slope-self.gain[d]), -0.005, 0.005), 0.8, 1.2)
        self.windows[d] += 1
        return True


class WeightedLearner(Learner):
    """Integrated applied-DAC/DIR/SWEN observer; no hidden plant state.

    Mixed-direction and off-time stay inside the energy balance. Unknown power,
    missing/railed referee samples remain hard boundaries. Brief switching and
    possible physical limiting contribute a configurable uncertainty estimate.
    A non-forgetting information matrix retains calibration through idle; poorly
    excited gains stay seeded. Uncertainty is a heuristic, not certified bounds.
    """
    def __init__(self,cfg):
        super().__init__(cfg)
        values=(cfg.observer_sensor_rms_W,cfg.observer_noise_correlation_s,
                cfg.observer_delay_uncertainty_s,cfg.observer_switch_uncertainty_s,
                cfg.observer_current_margin_A,cfg.observer_max_sigma_A,cfg.observer_min_on_s)
        if not all(math.isfinite(v) and v>=0 for v in values) or cfg.observer_max_sigma_A==0:
            raise ValueError('Invalid weighted-observer uncertainty settings')
        self.info=np.zeros((4,4)); self.rhs=np.zeros(4)
        self.prior=np.array([self.gain[0],self.offset[0],self.gain[1],self.offset[1]])
        self.excitation=np.zeros((2,3))
        self.accepted=0; self.last_weight=0.; self.last_sigma=0.; self.condition=0.
        self.reasons={}; self.last_residual=0.
        if cfg.initial_observer_state is not None:
            state=cfg.initial_observer_state
            if state.get('format')!='scv2-weighted-observer-v1':
                raise ValueError('Unsupported weighted-observer state')
            info=np.asarray(state['info'],dtype=float); rhs=np.asarray(state['rhs'],dtype=float)
            prior=np.asarray(state['prior'],dtype=float); excitation=np.asarray(state['excitation'],dtype=float)
            if info.shape!=(4,4) or rhs.shape!=(4,) or prior.shape!=(4,) or excitation.shape!=(2,3):
                raise ValueError('Malformed observer information dimensions')
            if not all(np.all(np.isfinite(x)) for x in (info,rhs,prior,excitation)):
                raise ValueError('Nonfinite observer information')
            if not np.allclose(info,info.T) or np.linalg.eigvalsh(info).min() < -1e-5:
                raise ValueError('Observer information must be positive semidefinite')
            windows=np.asarray(state['windows'],dtype=int)
            if windows.shape!=(2,) or np.any(windows<0) or state['accepted']<0:
                raise ValueError('Malformed observer counters')
            self.info,self.rhs,self.prior,self.excitation=info.copy(),rhs.copy(),prior.copy(),excitation.copy()
            self.windows=windows.copy(); self.accepted=int(state['accepted'])

    def state(self):
        # No anchor survives a restart: fresh aligned endpoints are required.
        return dict(format='scv2-weighted-observer-v1',info=self.info.tolist(),rhs=self.rhs.tolist(),
                    prior=self.prior.tolist(),excitation=self.excitation.tolist(),
                    windows=self.windows.tolist(),accepted=self.accepted)

    def reject(self,reason):
        self.rejected+=1; self.last_weight=0.
        self.reasons[reason]=self.reasons.get(reason,0)+1
        return False

    def observe(self,time,energy,totals):
        if self.anchor is None:
            self.anchor=time,energy,totals.copy(); return False
        t0,e0,s0=self.anchor
        if time-t0<self.cfg.window-1e-8: return False
        self.anchor=time,energy,totals.copy()
        c=self.cfg; delta=totals-s0; elapsed=time-t0
        if delta[5]>1e-8: return self.reject('unknown_input')
        if not (2<min(e0,energy) and max(e0,energy)<c.buffer_capacity-2):
            return self.reject('energy_rail')
        ontime=delta[9]+delta[10]
        if ontime<c.observer_min_on_s: return self.reject('insufficient_on_time')
        phi=delta[:4].copy()
        y=float(delta[4]-(energy-e0))
        bound=max(0.,delta[6])+max(0.,delta[7])+c.observer_delay_uncertainty_s*(totals[8]+s0[8])
        # Independent endpoint quantization plus correlated sensor-noise integral.
        variance=c.referee_quantum**2/6+2*c.observer_sensor_rms_W**2*c.observer_noise_correlation_s*elapsed+bound**2/3+.05**2
        self.last_sigma=math.sqrt(variance)
        h=phi[1]+phi[3]
        if h<=1e-6 or self.last_sigma/h>c.observer_max_sigma_A:
            return self.reject('too_uncertain')
        weight=1/variance
        self.last_weight=weight
        self.info+=weight*np.outer(phi,phi); self.rhs+=weight*phi*y
        active=[]
        for d in (0,1):
            if delta[9+d]>=c.observer_min_on_s:
                active.append(d); x=phi[2*d]/phi[2*d+1]
                self.points[d].append((float(x),float(y/h)))
                ex=weight*phi[2*d+1]**2
                self.excitation[d]+=ex*np.array([1.,x,x*x])
        # Fit offsets with gains fixed unless the accepted commands excite slopes.
        free=[1,3]
        for d in (0,1):
            w,x,x2=self.excitation[d]
            std=math.sqrt(max(0,x2/w-(x/w)**2)) if w else 0.
            if c.learn_gain and self.windows[d]>=5 and std>=c.gain_excitation_std:
                free.append(2*d)
        fixed=[k for k in range(4) if k not in free]
        theta=np.array([self.gain[0],self.offset[0],self.gain[1],self.offset[1]])
        # Modest priors retain unobserved parameters; data are never forgotten on idle.
        precision=np.array([100.,1.,100.,1.])
        lhs=self.info[np.ix_(free,free)]+np.diag(precision[free])
        rhs=self.rhs[free]+precision[free]*self.prior[free]
        if fixed: rhs-=self.info[np.ix_(free,fixed)]@theta[fixed]
        self.condition=float(np.linalg.cond(lhs))
        candidate=theta.copy(); candidate[free]=np.linalg.solve(lhs,rhs)
        old=theta.copy()
        for d in active:
            self.offset[d]=clip(self.offset[d]+clip(candidate[2*d+1]-self.offset[d],-c.max_offset_step,c.max_offset_step),-c.max_offset,c.max_offset)
            if 2*d in free:
                self.gain[d]=clip(self.gain[d]+clip(candidate[2*d]-self.gain[d],-.005,.005),.8,1.2)
            self.windows[d]+=1
        self.accepted+=1
        self.last_residual=float(y-phi@old)
        return bool(np.any(old!=np.array([self.gain[0],self.offset[0],self.gain[1],self.offset[1]])))


def source_manifest():
    paths = ['Core/Src/scap_referee.c', 'Core/Inc/scap_referee.h',
             'simulation/legacy_referee/scap_adaptive_core.c', 'simulation/legacy_referee/scap_adaptive_core.h',
             'simulation/legacy_referee/scap_adaptive_checkpoint.c', 'simulation/legacy_referee/scap_adaptive_checkpoint.h',
             'simulation/legacy_referee/scap_adaptive_math.c', 'simulation/legacy_referee/scap_adaptive_math.h',
             'Core/Src/can_protocol.c', 'simulation/scv2_sim/native.py',
             'Core/Src/stm32g4xx_it.c', 'Core/Src/scap_io_owner.c',
             'Core/Inc/scap_power_policy.h', 'Core/Src/scap_power_policy.c',
             'Core/Inc/app_constants.h', 'Core/Src/app_constants.c',
             'Core/Src/referee_uart.c', 'Core/Src/capacitor_monitor.c',
             'simulation/scv2_sim/model.py', 'simulation/scv2_sim/run.py', 'simulation/scv2_sim/experiments.py']
    return {p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths if (ROOT/p).exists()}


def dashboard_contract(path):
    """Read field names and parser with AST; do not start Qt or open a serial port."""
    tree = ast.parse(Path(path).read_text(encoding='utf-8'))
    assignment = next(n for n in tree.body if isinstance(n, ast.Assign) and
                      any(isinstance(t, ast.Name) and t.id == 'FIELDS' for t in n.targets))
    fields = [n.args[0].value for n in assignment.value.elts]
    return fields
