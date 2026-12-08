"""Behavioral checks against source equations and observable learning invariants."""
import ast
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from scv2_sim.model import (FW, ROOT, Config, EnergyPI, FastPath, Learner, LegacyPolicy,
                   Supervisor, dashboard_contract, PowerDisturbance, referee_packet, Scv2Policy)
from scv2_sim.run import simulate, write_t1


class ControlTests(unittest.TestCase):
    def test_seed_preserves_existing_mapping(self):
        learner = Learner(Config())
        a, b = learner.coefficients()
        np.testing.assert_array_equal(a, [FW['A_INP'], FW['A_INN']])
        np.testing.assert_array_equal(b, [FW['B_INP'], FW['B_INN']])
        for p, vb, vc, il in [(80,24,15,1), (80,24,15,9), (120,24,6,20)]:
            i, dac, d, limited, _ = FastPath().step(p,vb,vc,il,a,b,.001)
            limit = min(10,vc*15/vb)
            expected = min(limit,max(-limit,p/vb-il))
            self.assertAlmostEqual(i, expected)
            self.assertEqual(dac, int(min(4095,max(0,a[d]+b[d]*expected))))
            self.assertEqual(limited, abs(p/vb-il)>limit)

    def test_direction_gate_at_50khz(self):
        a,b = Learner(Config()).coefficients()
        f = FastPath()
        f.step(100,24,15,0,a,b,.00002)  # positive transition
        for _ in range(9):
            i,_,d,_,_ = f.step(0,24,15,1,a,b,.00002)
            self.assertEqual((i,d),(0,0))
        i,_,d,_,_ = f.step(0,24,15,1,a,b,.00002)
        self.assertEqual(d,1)
        self.assertEqual(i,-1)

    def test_legacy_continuous_margins(self):
        l = LegacyPolicy()
        self.assertEqual(l.step(80,50,True,20,1,True,True),(60,True))
        self.assertEqual(l.step(80,51,True,20,1,True,True),(90,True))
        self.assertEqual(l.step(80,19,True,200,0,True,True),(70,True))
        self.assertEqual(l.step(80,20,True,200,0,True,True),(100,True))

    def test_burst_cycle_and_reversal(self):
        l=LegacyPolicy()
        def step(e): return l.step(80,e,True,70,1,True,True)
        self.assertEqual(step(40),(70,False))
        self.assertEqual(step(50),(120,True))
        self.assertEqual(step(20),(70,False))
        self.assertEqual(step(10),(20,True))
        self.assertEqual(step(50),(70,False))
        self.assertEqual(step(60),(120,True))
        self.assertEqual(l.step(80,60,False,70,1,True,True),(0,False))
        self.assertEqual(l.state,'unseeded')

    def test_minimum_on_and_fault_bypass(self):
        s=Supervisor()
        self.assertTrue(s.switch(True,.001))
        self.assertTrue(s.switch(False,.020))
        self.assertFalse(s.switch(False,.051))
        self.assertTrue(s.switch(True,.053))
        s.permits(31,15)
        self.assertFalse(s.switch(True,.054,bad=True))
        s.permits(24,15)
        self.assertFalse(s.switch(True,.055))
        self.assertTrue(s.switch(True,.556))

    def test_voltage_lock_hysteresis(self):
        s=Supervisor()
        self.assertFalse(s.permits(24,26.3)[0])
        self.assertFalse(s.permits(24,26.25)[0])
        self.assertTrue(s.permits(24,26.19)[0])
        self.assertFalse(s.permits(24,5.25)[1])
        self.assertFalse(s.permits(24,5.30)[1])
        self.assertTrue(s.permits(24,5.37)[1])

    def test_pi_freezes_integrator_and_resumes_bumpless(self):
        p=EnergyPI(Config(target_energy=40))
        p.observation(40,.1,True)
        p.observation(45,.1,True)
        z=p.z
        p.observation(45,.1,False)
        self.assertEqual(p.z,z)
        p.stale()
        p.observation(45,.1,False)
        self.assertEqual(p.trim,5.2)

    def test_pi_can_recover_from_clipped_buffer(self):
        p=EnergyPI(Config(target_energy=40))
        p.was_stale=False; p.z=-25
        before=p.z
        p.observation(60,.1,True)
        self.assertGreater(p.z,before)
        self.assertGreater(p.trim,-5)


class AvailabilityTests(unittest.TestCase):
    def test_blocked_pi_state_is_frozen_but_candidate_can_change_direction(self):
        pi=EnergyPI(Config()); pi.was_stale=False; pi.z=3; pi.trim=4
        pi.observation(60,.1,True,controllable=False)
        self.assertEqual((pi.z,pi.trim),(3,4))
        self.assertTrue(pi.suspended)
        self.assertGreater(pi.preview(60),0)
        pi.observation(31,.1,True,controllable=True)
        self.assertFalse(pi.suspended); self.assertNotEqual(pi.z,3)

    def test_full_charge_and_empty_discharge_disable_without_false_learning(self):
        for mode in ('pi','adaptive'):
            for vc,load in ((26.31,25),(5.25,200)):
                with self.subTest(mode=mode,vc=vc):
                    c=Config(duration=2,initial_vcap=vc,adc_noise_counts=0)
                    rows,events,summary=simulate(c,mode,inputs=lambda t:(24,load,80))
                    self.assertTrue(all(not r['swen'] for r in rows if r['time_s']>.16))
                    self.assertTrue(all(not r['pi_active'] for r in rows))
                    self.assertTrue(all(r['pi_z_W']==0 for r in rows))
                    self.assertEqual(summary['accepted_windows'],[0,0]); self.assertFalse(events)
                    self.assertLessEqual(summary['switching_while_voltage_blocked_s'],.051)
                    self.assertIsNone(summary['controllable_energy_rmse_J'])

    def test_opposite_direction_can_resume_from_either_voltage_lock(self):
        for vc,first,second,expected_dir in ((26.31,25,150,0),(5.25,200,25,1)):
            c=Config(duration=2,initial_vcap=vc,adc_noise_counts=0,activation_policy='scv2')
            rows,_,summary=simulate(c,'adaptive',inputs=lambda t:(24,first if t<.8 else second,80))
            self.assertTrue(all(not r['swen'] for r in rows if .16<r['time_s']<.79))
            resumed=[r for r in rows if .81<r['time_s']<1 and r['swen']]
            self.assertTrue(resumed)
            self.assertTrue(all(r['dir_out']==expected_dir for r in resumed))
            self.assertLessEqual(summary['switching_while_voltage_blocked_s'],.051)

    def test_thirty_joule_target_converges_when_storage_can_transfer(self):
        for mode in ('pi','adaptive'):
            for start in (10,50):
                c=Config(duration=18,initial_buffer=start,adc_noise_counts=0,activation_policy='scv2')
                rows,_,summary=simulate(c,mode,inputs=lambda t:(24,35,80))
                tail=[r['buffer_J'] for r in rows if r['time_s']>15]
                self.assertLess(abs(float(np.mean(tail))-30),2,(mode,start,np.mean(tail)))
                self.assertGreater(summary['pi_active_s'],15)



class SharedPolicyTests(unittest.TestCase):
    def test_continuous_pi_is_available_on_both_sides_of_target(self):
        for energy in (10, 30, 50):
            for direction, load in ((True, 25), (False, 200)):
                p=Scv2Policy()
                self.assertEqual(p.step(80,energy,True,load,direction,True,True,trim=3),(83,True))

    def test_every_algorithm_keeps_exact_firmware_burst_cycle(self):
        for trim in (None, -25, 0, 25):
            p=Scv2Policy()
            def step(e,load=70): return p.step(80,e,True,load,True,True,True,trim=trim)
            for e,wanted in ((30,(70,False)),(50,(120,True)),(30,(120,True)),
                             (20,(70,False)),(10,(20,True)),(30,(20,True)),
                             (50,(70,False)),(60,(120,True))):
                self.assertEqual(step(e),wanted)
            step(30,53); self.assertTrue(p.burst)  # 27 W retains burst mode
            step(30,50); self.assertFalse(p.burst) # 30 W leaves burst mode
            self.assertEqual(p.step(80,50,False,70,True,True,True,trim=trim),(0,False))
            self.assertFalse(p.burst); self.assertEqual(p.state,'unseeded')

    def test_voltage_block_preserves_candidate_so_fast_dir_can_reverse(self):
        for direction in (True,False):
            p=Scv2Policy()
            self.assertEqual(p.step(80,30,True,200,direction,False,False,trim=7),(87,False))

    def test_burst_holds_pi_and_dropout_removes_source(self):
        c=Config(duration=8,dropout_start=5,dropout_end=7,adc_noise_counts=0)
        rows,events,summary=simulate(c,'adaptive',inputs=lambda t:(24,70,80))
        self.assertTrue(any(r['swen'] for r in rows))
        self.assertTrue(any(r['burst'] and not r['swen'] for r in rows))
        self.assertTrue(all(r['pi_z_W']==0 for r in rows if r['fresh'] and r['burst']))
        self.assertTrue(all(not r['pi_active'] for r in rows if r['burst']))
        self.assertGreater(summary['energy_wait_s'],1)
        self.assertGreater(summary['switching_edges'],2)
        self.assertFalse(any(5.4<e['time_s']<7.6 for e in events))

    def test_no_high_power_energy_sign_gate(self):
        for start,load in ((10,25),(50,200)):
            rows,_,s=simulate(Config(duration=1,initial_buffer=start,adc_noise_counts=0),'adaptive',inputs=lambda t:(24,load,80))
            self.assertTrue(all(r['swen'] for r in rows if .11<r['time_s']<.2))
            self.assertEqual(s['energy_wait_s'],0)

    def test_retired_policies_are_rejected_explicitly(self):
        for old in ('threshold_burst','continuous'):
            with self.assertRaisesRegex(ValueError,'retired'):
                simulate(Config(duration=.1,activation_policy=old),'adaptive')

    def test_learning_still_works_during_long_eligible_discharge(self):
        c=Config(duration=12,profile='manual',manual_load=200,initial_buffer=20,
                 capacitance=50,adc_noise_counts=0)
        rows,events,s=simulate(c,'adaptive')
        self.assertGreater(s['accepted_windows'][1],5)
        self.assertGreater(s['final_offsets_A'][1],-.4)
        self.assertLess(s['final_offsets_A'][1],-.2)
        self.assertEqual(s['accepted_windows'][0],0)
        self.assertTrue(events)


class LearningTests(unittest.TestCase):
    def drive(self,l,offset=.45,gain=1.0,d=0,varied=False,invalid=False):
        totals=np.zeros(6)
        l.observe(0,40,totals)
        for k in range(1,201):
            u=(.5+(k%7)*.6) if varied else 2.0
            if d: u=-u
            h=24*.6
            totals[2*d]+=h*u
            totals[2*d+1]+=h
            # A matched load/budget makes delta E zero. This is an analytical fixture.
            totals[4]+=h*(gain*u+offset)
            totals[5]+=.6 if invalid else 0
            l.observe(k*.6,40,totals)

    def test_offset_recovers_without_slope_excitation(self):
        l=Learner(Config(learn_gain=True))
        self.drive(l)
        self.assertAlmostEqual(l.offset[0],.45,places=5)
        np.testing.assert_array_equal(l.gain,[1,1])
        self.assertEqual(l.windows[1],0)
        self.assertEqual(l.offset[1],0)

    def test_gain_recovers_only_with_excitation(self):
        l=Learner(Config(learn_gain=True))
        self.drive(l,offset=-.35,gain=1.08,d=1,varied=True)
        self.assertAlmostEqual(l.gain[1],1.08,places=4)
        self.assertAlmostEqual(l.offset[1],-.35,places=3)

    def test_inverse_map(self):
        l=Learner(Config())
        l.gain[:]=[1.1,.9]; l.offset[:]=[.4,-.3]
        a,b=l.coefficients()
        for d,i in [(0,3),(1,-4)]:
            dac=a[d]+b[d]*i
            u=(dac-FW['A_INP' if d==0 else 'A_INN'])/FW['B_INP' if d==0 else 'B_INN']
            self.assertAlmostEqual(l.gain[d]*u+l.offset[d],i)

    def test_reject_disabled_mixed_and_clipped(self):
        l=Learner(Config())
        self.drive(l,invalid=True)
        self.assertEqual(sum(l.windows),0)
        for energy,totals in [(40,np.array([10,10,-10,10,0,0.])),(60,np.zeros(6))]:
            l=Learner(Config()); l.observe(0,40,np.zeros(6))
            self.assertFalse(l.observe(1,energy,totals))
            self.assertEqual(sum(l.windows),0)

    def test_dropout_freezes_learning_and_restarts_window(self):
        c=Config(duration=5,dropout_start=2,dropout_end=4,capacitance=50,activation_policy='scv2')
        rows,events,_=simulate(c,'adaptive')
        self.assertGreater(len(events),0)
        for e in events:
            self.assertFalse(2.11<e['time_s']<4.69)
        stale=[r for r in rows if not r['fresh'] and r['time_s']>2.5]
        self.assertTrue(stale)
        self.assertEqual(len({r['pi_trim_W'] for r in stale}),1)
        self.assertTrue(all(r['swen']==1 for r in stale))
        self.assertTrue(all(r['pset_W']==75 for r in stale))
        rows,_,_=simulate(Config(duration=4,dropout_start=2,dropout_end=5,power_dropout=True),'adaptive')
        self.assertTrue(all(r['swen'] for r in rows if 2.4<r['time_s']<3.5))

    def test_quantized_simulation_reproducible(self):
        c=Config(duration=1)
        self.assertEqual(simulate(c,'adaptive'),simulate(c,'adaptive'))


class DisturbanceTests(unittest.TestCase):
    def config(self,**kwargs):
        return Config(**dict({'profile':'noisy_linear','dt':.0001,'duration':2,'idle_seconds':0,
                      'load_noise_peak_W':50,'measurement_noise_peak_W':50},**kwargs))

    def test_envelope_slew_range_and_independent_bounded_noise(self):
        c=self.config(); d=PowerDisturbance(c)
        self.assertLessEqual(np.max(np.abs(np.diff(d.base)))/c.dt,2000+1e-6)
        self.assertGreaterEqual(d.base.min(),-100); self.assertLessEqual(d.base.max(),300)
        self.assertGreater(d.base.max()-d.base.min(),399)
        for noise in (d.physical,d.measurement):
            self.assertLessEqual(abs(noise).max(),50)
            self.assertGreater(abs(noise).max(),35)
        self.assertLess(abs(np.corrcoef(d.physical,d.measurement)[0,1]),.2)
        np.testing.assert_array_equal(d.physical,PowerDisturbance(c).physical)

    def test_noise_resolves_band_and_includes_1khz(self):
        c=self.config(duration=1); d=PowerDisturbance(c)
        frequencies=np.fft.rfftfreq(len(d.physical),c.dt)
        spectrum=abs(np.fft.rfft(d.physical))
        self.assertGreater(spectrum[np.argmin(abs(frequencies-1000))],1)
        self.assertLess(np.max(spectrum[frequencies>1001]),1e-6)
        self.assertLess(np.max(spectrum[frequencies<99]),1e-6)
        with self.assertRaises(ValueError): PowerDisturbance(self.config(dt=.001))

    def test_reporting_deviations_integrate_power_not_power_derivative(self):
        c=Config(duration=.1,initial_buffer=10,referee_power_gain=1.1,referee_power_offset_W=2)
        rows,_,summary=simulate(c,'adaptive',inputs=lambda t:(24,35,80,False,False,False))
        self.assertAlmostEqual(summary['final_ideal_buffer_J'],10+(80-35)*.1)
        self.assertAlmostEqual(summary['final_referee_bucket_J'],10+(80-(1.1*35+2))*.1)
        # Packet gain/offset are independent of power-meter gain/offset.
        self.assertEqual(referee_packet(20,Config(referee_energy_gain=1.1,referee_energy_offset_J=2)),24)

    def test_physical_and_measurement_noise_enter_separate_paths(self):
        c=self.config(duration=.1)
        rows,_,_=simulate(c,'pi')
        self.assertTrue(any(abs(r['load_W']-r['load_base_W'])>1 for r in rows))
        for r in rows:
            expected=c.load_gain*r['load_W']+24*c.load_offset+r['measurement_noise_W']
            self.assertLess(abs(r['load_measured_W']-expected),.6)



class LoadCombinationTests(unittest.TestCase):
    def test_all_patterns_respect_envelope_and_slew_with_and_without_idle(self):
        from dataclasses import replace
        base=Config(profile='noisy_linear',duration=3,dt=.0001,idle_seconds=0,manual_load=25)
        for pattern in ('alternating','triangle','sine','chirp','random_steps','acceleration_brake','near_budget','startup_reversals'):
            for idle in (0,.5):
                with self.subTest(pattern=pattern,idle=idle):
                    cfg=replace(base,load_pattern=pattern,idle_seconds=idle,active_seconds=2,load_dwell_jitter=.5)
                    d=PowerDisturbance(cfg)
                    self.assertGreaterEqual(d.base.min(),cfg.load_min_W-1e-8)
                    self.assertLessEqual(d.base.max(),cfg.load_max_W+1e-8)
                    self.assertLessEqual(abs(np.diff(d.base)).max()/cfg.dt,2000+1e-6)
                    self.assertGreater(np.ptp(d.base),1)

    def test_broadband_noise_is_seeded_bounded_and_bandlimited(self):
        from dataclasses import replace
        c=Config(profile='noisy_linear',duration=1,dt=.0001,idle_seconds=0,
                 load_noise_peak_W=50,measurement_noise_peak_W=50,
                 load_noise_kind='bandlimited',measurement_noise_kind='bandlimited')
        d=PowerDisturbance(c); f=np.fft.rfftfreq(len(d.physical),c.dt)
        for signal in (d.physical,d.measurement):
            self.assertLessEqual(abs(signal).max(),50+1e-9)
            self.assertGreater(abs(signal).max(),49)
            spectrum=abs(np.fft.rfft(signal))
            self.assertLess(spectrum[(f<100)|(f>1000)].max(),1e-6)
        np.testing.assert_array_equal(d.physical,PowerDisturbance(c).physical)
        self.assertFalse(np.array_equal(d.physical,PowerDisturbance(replace(c,seed=17)).physical))
        self.assertLess(abs(np.corrcoef(d.physical,d.measurement)[0,1]),.1)

    def test_startup_reversals_separate_motion_sign_from_power_sign(self):
        from matrix import configurations
        _,c=next(configurations(['startup_reversals']))
        self.assertEqual((c.duration,c.idle_seconds,c.active_seconds),(60,0,10))
        self.assertEqual((c.load_noise_peak_W,c.measurement_noise_peak_W),(50,50))
        self.assertGreater(c.dropout_start,c.duration)
        from dataclasses import replace
        d=PowerDisturbance(replace(c,duration=11,dt=.001,load_noise_peak_W=0,measurement_noise_peak_W=0))
        def sample(t):
            k=round(t/.001)
            return d.base[k],d.motion_phase[k],d.motion_direction[k]
        for t,phase,power in ((.8,1,300),(1.9,2,120),(3,3,-100),(4.7,4,25)):
            forward=sample(t); backward=sample(t+5)
            self.assertEqual((forward[1],backward[1]),(phase,phase))
            self.assertEqual((forward[2],backward[2]),(1,-1))
            self.assertAlmostEqual(forward[0],power,places=4)
            self.assertAlmostEqual(backward[0],160 if phase==2 else power,places=4)
        self.assertEqual(sample(10.8)[2],1)

    def test_tones_and_catalog_factorial_coverage(self):
        from matrix import catalog,configurations
        cases=catalog()['cases']; self.assertEqual(len({c['id'] for c in cases}),len(cases))
        factorial=[c for c in cases if 'factorial' in c['tags']]
        self.assertEqual(len(factorial),8)
        self.assertTrue(all({**catalog()['base'],**c['overrides']}['load_noise_peak_W']>0 and {**catalog()['base'],**c['overrides']}['measurement_noise_peak_W']>0 for c in cases))
        for _,cfg in configurations(['tone_*'],duration=1):
            cfg.idle_seconds=0; d=PowerDisturbance(cfg)
            spectrum=abs(np.fft.rfft(d.physical)); f=np.fft.rfftfreq(len(d.physical),cfg.dt)
            self.assertAlmostEqual(f[np.argmax(spectrum)],cfg.noise_tone_Hz)
        case,cfg=next(configurations(['triangle_both'],[17],duration=2,overrides={'load_slew_W_per_s':1200}))
        self.assertEqual(cfg.seed,17); self.assertEqual(cfg.load_slew_W_per_s,1200)
        self.assertEqual(cfg.load_pattern,'triangle')

    def test_combined_dropout_smoke_actually_exceeds_freshness_timeout(self):
        from matrix import configurations
        _,cfg=next(configurations(['both_dropout'],smoke=True))
        rows,_,_=simulate(cfg,'adaptive')
        self.assertFalse(rows[-1]['fresh'])
        self.assertFalse(rows[-1]['power_fresh'])
        self.assertTrue(rows[-1]['swen'])
        self.assertEqual(rows[-1]['feedback_phase'],3)
        self.assertEqual(rows[-1]['pset_W'],75)

    def test_invalid_patterns_and_noise_fail_visibly(self):
        from dataclasses import replace
        c=Config(profile='noisy_linear',duration=.1,dt=.0001)
        for cfg in (replace(c,load_pattern='oops'),replace(c,load_noise_kind='oops'),
                    replace(c,load_pattern='random_steps',load_dwell_jitter=1)):
            with self.assertRaises(ValueError): PowerDisturbance(cfg)



class DashboardTests(unittest.TestCase):
    def test_real_parser_accepts_export_and_masks_stale_buffer(self):
        path=ROOT.parent/'scv2-dashboard/src/scv2_dashboard.py'
        fields=dashboard_contract(path)
        self.assertEqual(len(fields),69)
        tree=ast.parse(path.read_text())
        body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ('parse_t1','graph_values')]
        namespace={'FIELDS':[SimpleNamespace(name=f) for f in fields], 'math':math,
                   'CAN_DECISION':4,'UART_DECISION':5}
        exec(compile(ast.Module(body=body,type_ignores=[]),str(path),'exec'),namespace)
        rows,_,_=simulate(Config(duration=2,dropout_start=.5,dropout_end=3),'legacy')
        with tempfile.TemporaryDirectory() as directory:
            file=Path(directory)/'legacy.t1'
            write_t1(file,rows,'legacy',fields)
            samples=[namespace['parse_t1'](line) for line in file.read_text().splitlines()]
        self.assertEqual(len(samples),len(rows))
        self.assertTrue(any(s['uart_e_fresh'] for s in samples))
        for s in samples:
            values=namespace['graph_values'](s)
            if not s['uart_e_fresh']:
                self.assertTrue(math.isnan(values[0]))
            self.assertEqual(s['dac1_ch1'],s['dac1_ch2'])


if __name__=='__main__': unittest.main()
