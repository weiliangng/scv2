"""Packet loss and electrical link loss must take different control paths."""
from dataclasses import replace
import unittest
from scv2_sim.model import Config
from scv2_sim.run import simulate


class HoldoverTests(unittest.TestCase):
    def test_no_packets_healthy_link_starts_at_exactly_fifty(self):
        rows,_,_=simulate(Config(duration=.3,adc_noise_counts=0),'adaptive',
            inputs=lambda t:(24,25,80,False,False,True))
        self.assertTrue(all(r['pset_W']==50 and r['feedback_phase']==2 for r in rows))
        self.assertTrue(all(r['swen'] for r in rows if r['time_s']>.02))
        self.assertTrue(all(r['pi_z_W']==0 for r in rows))

    def test_hold_70_at_65_once_then_bumpless_recovery(self):
        cfg=Config(duration=5,learning_observer='weighted',adc_noise_counts=0,dropout_start=1,dropout_end=3,initial_learned_offsets=(.45,-.35))
        rows,events,s=simulate(cfg,'adaptive',inputs=lambda t:(24,25,70))
        held=[r for r in rows if 1.5<r['time_s']<3]
        self.assertTrue(all(r['pset_W']==65 and r['swen'] and r['feedback_phase']==3 for r in held))
        for key in ('pi_z_W','gain_pos','gain_neg','offset_pos_A','offset_neg_A','windows_pos','windows_neg'):
            self.assertEqual(len({r[key] for r in held}),1,key)
        self.assertTrue(s['buffer_never_zero'])
        after=next(r for r in rows if r['time_s']>=3.1)
        self.assertAlmostEqual(after['pset_W'],65,delta=1)

    def test_lost_budget_is_held_but_electrical_loss_uses_shutdown(self):
        cfg=Config(duration=3,dropout_start=1,dropout_end=4,power_dropout=True,adc_noise_counts=0)
        rows,_,_=simulate(cfg,'adaptive',inputs=lambda t:(24,25,70))
        self.assertTrue(all(r['pset_W']==65 and r['swen'] for r in rows if r['time_s']>1.5))
        down=replace(cfg,bus_dropout_start=1,bus_dropout_end=4)
        rows,_,_=simulate(down,'adaptive',inputs=lambda t:(24,25,70))
        self.assertTrue(all(not r['swen'] and r['pset_W']==0 for r in rows if r['time_s']>1.1))

    def test_explicit_disable_is_never_overridden_by_missing_packets(self):
        cfg=Config(duration=2,referee_delay=0,dropout_start=.5,dropout_end=3,power_dropout=True)
        rows,_,_=simulate(cfg,'adaptive',inputs=lambda t:(24,25,70,True,True,True,False))
        self.assertTrue(all(not r['swen'] for r in rows))
        self.assertTrue(all(r['feedback_phase']==5 for r in rows))


if __name__=='__main__':unittest.main()
