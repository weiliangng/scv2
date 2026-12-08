"""The dashboard and CLI share one continuous experiment definition."""
import unittest
import numpy as np
from scv2_sim.experiments import Sequence, run_experiment
from matrix import configurations


class ExperimentTests(unittest.TestCase):
    def test_preview_and_full_schedule_have_the_same_prefix(self):
        short=Sequence(7,duration=1)
        longer=Sequence(7,duration=2)
        np.testing.assert_array_equal(short.base,longer.base[:len(short.base)])
        np.testing.assert_array_equal(short.physical,longer.physical[:len(short.base)])
        self.assertEqual(short.duration,1)
        self.assertEqual(short.stages[0]['label'],'calibration')

    def test_shared_runner_returns_matched_frozen_comparison_and_context(self):
        _,cfg=next(configurations(['startup_reversals'],duration=1,overrides={'learning_observer':'weighted'}))
        progress=[]; baseline_progress=[]
        rows,events,summary,frozen=run_experiment(cfg,'adaptive','retention',True,
            on_row=lambda r:progress.append(r['time_s']),on_comparison_row=lambda r:baseline_progress.append(r['time_s']))
        self.assertEqual(len(rows),100); self.assertEqual(len(frozen),100)
        self.assertEqual(progress,baseline_progress)
        self.assertEqual(summary['experiment'],'retention')
        self.assertEqual(summary['run_configuration']['learning_observer'],'weighted')
        self.assertTrue(summary['stages']); self.assertTrue(summary['checkpoints'])
        for key in ('load_W','buffer_J','gain_pos','gain_neg','offset_pos_A','offset_neg_A'):
            np.testing.assert_array_equal([r[key] for r in rows],[r[key] for r in frozen])


if __name__=='__main__': unittest.main()
