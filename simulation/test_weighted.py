"""Identification invariants for the experimental applied-DAC observer."""
from dataclasses import replace
import unittest

import numpy as np
from scv2_sim.model import Config, WeightedLearner
from scv2_sim.run import simulate


def observations(learner,count=160,bound=0.):
    totals=np.zeros(11); learner.observe(0,40,totals)
    # Same energy endpoints, varied known exogenous balance. Off-time remains
    # inside each 0.6 s interval; both converter directions are represented.
    patterns=[(.35,2.,.15,-3.),(.1,5.,.4,-5.),(.3,3.,.2,-8.),(.2,7.,.3,-2.)]
    for k in range(count):
        tp,up,tn,un=patterns[k%len(patterns)]
        phi=np.array([24*tp*up,24*tp,24*tn*un,24*tn])
        totals[:4]+=phi
        totals[4]+=phi@np.array([1.06,.45,.94,-.35])
        totals[6]+=bound; totals[9]+=tp; totals[10]+=tn
        learner.observe((k+1)*.6,40,totals)
    return totals


class WeightedTests(unittest.TestCase):
    def test_mixed_direction_and_off_intervals_identify_four_parameters(self):
        learner=WeightedLearner(Config(learn_gain=True))
        observations(learner)
        np.testing.assert_allclose(learner.gain,[1.06,.94],atol=.005)
        np.testing.assert_allclose(learner.offset,[.45,-.35],atol=.03)
        self.assertEqual(learner.accepted,160)
        self.assertTrue(all(learner.windows==160))

    def test_bounded_uncertainty_reduces_information_not_whole_window(self):
        good=WeightedLearner(Config(learn_gain=True))
        disturbed=WeightedLearner(Config(learn_gain=True))
        observations(good,8); observations(disturbed,8,bound=2)
        self.assertEqual(good.accepted,disturbed.accepted)
        self.assertLess(disturbed.last_weight,good.last_weight)
        self.assertLess(np.trace(disturbed.info),np.trace(good.info))

    def test_idle_preserves_parameters_and_information_exactly(self):
        learner=WeightedLearner(Config(learn_gain=True)); totals=observations(learner,60)
        before=(learner.gain.copy(),learner.offset.copy(),learner.info.copy(),learner.rhs.copy())
        for k in range(1,61): learner.observe(36+k*.6,40,totals)
        for a,b in zip(before,(learner.gain,learner.offset,learner.info,learner.rhs)):
            np.testing.assert_array_equal(a,b)

    def test_unknown_input_and_rail_cannot_be_hidden_by_low_weight(self):
        for hard,energy in ((.001,40),(0,60)):
            learner=WeightedLearner(Config()); totals=np.zeros(11)
            learner.observe(0,40,totals)
            totals[1]=14.4; totals[0]=28.8; totals[9]=.6; totals[5]=hard
            self.assertFalse(learner.observe(.6,energy,totals))
            self.assertEqual(learner.accepted,0)

    def test_information_checkpoint_preserves_history_and_requires_new_anchor(self):
        original=WeightedLearner(Config(learn_gain=True)); observations(original,60)
        cfg=Config(learn_gain=True,initial_learned_gains=tuple(original.gain),
                   initial_learned_offsets=tuple(original.offset),initial_observer_state=original.state())
        restored=WeightedLearner(cfg)
        np.testing.assert_array_equal(original.info,restored.info)
        np.testing.assert_array_equal(original.rhs,restored.rhs)
        np.testing.assert_array_equal(original.excitation,restored.excitation)
        self.assertIsNone(restored.anchor)
        self.assertEqual(restored.accepted,original.accepted)
        bad=original.state(); bad['info'][0][0]=-1
        with self.assertRaises(ValueError): WeightedLearner(replace(cfg,initial_observer_state=bad))

    def test_live_off_intervals_are_usable_but_frozen_comparator_never_updates(self):
        cfg=Config(duration=8,learning_observer='weighted',profile='manual',manual_load=200,
                   initial_vcap=20,adc_noise_counts=0)
        rows,events,summary=simulate(cfg,'adaptive')
        self.assertGreater(summary['accepted_windows'][1],5)
        self.assertAlmostEqual(summary['final_offsets_A'][1],-.35,delta=.08)
        stop=3.
        rows,_,_=simulate(replace(cfg,learning_stop_s=stop),'adaptive')
        after=[r for r in rows if r['time_s']>=stop]
        self.assertTrue(all(r['offset_neg_A']==after[0]['offset_neg_A'] for r in after))

    def test_dropout_and_full_storage_do_not_create_false_updates(self):
        cfg=Config(duration=6,learning_observer='weighted',profile='manual',manual_load=200,
                   initial_vcap=20,adc_noise_counts=0,dropout_start=2,dropout_end=4)
        rows,events,s=simulate(cfg,'adaptive')
        self.assertTrue(events)
        self.assertFalse(any(2.4<e['time_s']<4.69 for e in events))
        for vc,load in ((26.31,25),(5.25,200)):
            c=replace(cfg,duration=2,initial_vcap=vc,manual_load=load,dropout_start=100)
            rows,events,s=simulate(c,'adaptive')
            self.assertFalse(events)
            self.assertTrue(all(not r['swen'] for r in rows if r['time_s']>.16))
            self.assertEqual(s['accepted_windows'],[0,0])


if __name__=='__main__': unittest.main()
