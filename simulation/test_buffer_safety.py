"""Check every physics step, including minima hidden between 100 Hz plot rows."""
import unittest
from scv2_sim.model import Config
from scv2_sim.run import simulate


class BufferTests(unittest.TestCase):
    def test_qualified_nominal_run_never_depletes(self):
        rows,_,summary=simulate(Config(duration=4,adc_noise_counts=0), 'adaptive')
        self.assertTrue(summary['buffer_never_zero'])
        self.assertGreater(summary['minimum_buffer_J'],0)
        self.assertLessEqual(summary['minimum_buffer_J'], min(r['buffer_J'] for r in rows))

    def test_sub_plot_interval_depletion_cannot_be_hidden(self):
        # No actuator/source. A 1 ms load pulse empties a 0.1 J buffer;
        # it recovers before the next 10 ms plot row.
        c=Config(duration=.03,dt=.0001,initial_buffer=.1)
        rows,_,s=simulate(c,'adaptive',inputs=lambda t:(24,1000 if .002<=t<.003 else -100,80,False,False,False))
        self.assertTrue(all(r['buffer_J']>0 for r in rows))
        self.assertEqual(s['minimum_buffer_J'],0)
        self.assertFalse(s['buffer_never_zero'])
        self.assertGreater(s['buffer_empty_s'],0)
        self.assertGreater(s['first_buffer_zero_s'],.002)

    def test_referee_depletion_is_checked_separately(self):
        c=Config(duration=.2,initial_buffer=1,referee_power_offset_W=100)
        _,_,s=simulate(c,'adaptive',inputs=lambda t:(24,20,80,False,False,False))
        self.assertGreater(s['minimum_buffer_J'],0)
        self.assertEqual(s['minimum_referee_buffer_J'],0)
        self.assertFalse(s['buffer_never_zero'])
        self.assertIsNone(s['first_buffer_zero_s'])
        self.assertIsNotNone(s['first_referee_buffer_zero_s'])


if __name__=='__main__':unittest.main()
