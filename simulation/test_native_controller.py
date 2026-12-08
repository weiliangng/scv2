"""C controller/reference parity, source policy, and interrupted EEPROM writes."""
import ctypes as ct
from dataclasses import replace
import unittest
import numpy as np

from scv2_sim.model import Config, WeightedLearner, EnergyPI
from scv2_sim.native import Core, F4, library, NativeWeightedLearner, NativeEnergyPI, packet_policy
from test_weighted import observations


Read = ct.CFUNCTYPE(ct.c_bool,ct.c_uint16,ct.POINTER(ct.c_uint32))
Write = ct.CFUNCTYPE(ct.c_bool,ct.c_uint16,ct.c_uint32)


class NativeControllerTests(unittest.TestCase):
    def test_c_learner_tracks_reference_and_retains_idle(self):
        cfg=Config(learn_gain=True)
        native=NativeWeightedLearner(cfg); reference=WeightedLearner(cfg)
        total=observations(native,160);observations(reference,160)
        np.testing.assert_allclose(native.gain,reference.gain,atol=.0001)
        np.testing.assert_allclose(native.offset,reference.offset,atol=.001)
        before=native.gain.copy(),native.offset.copy(),native.info.copy()
        for i in range(20):native.observe(96+(i+1)*.6,40,total)
        for x,y in zip(before,(native.gain,native.offset,native.info)):np.testing.assert_array_equal(x,y)

    def test_c_pi_matches_reference_and_hold_is_bumpless(self):
        cfg=Config();a=NativeEnergyPI(cfg);b=EnergyPI(cfg)
        for energy in [30,35,31,22,29,30]*10:
            a.observation(energy,.1,True);b.observation(energy,.1,True)
            self.assertAlmostEqual(a.z,b.z,places=4)
        z=a.z;a.trim=-5;a.stale()
        for _ in range(10):a.observation(50,.1,False,False)
        self.assertEqual(a.z,z)
        a.observation(40,.1,False,True)
        self.assertAlmostEqual(a.trim,-5,places=5)
        a.trim=-5;a.stale();a.observation(60,.3,True,True)
        self.assertAlmostEqual(a.trim,-5,places=5)

    def test_startup_hold_disable_and_link_failure(self):
        initial=packet_policy(True,False,False,budget=0)
        self.assertEqual((initial.budget,initial.trim,initial.phase,initial.active),(50,0,2,True))
        for _ in range(100):
            held=packet_policy(True,True,False,budget=70)
            self.assertEqual((held.budget+held.trim,held.phase,held.active),(65,3,True))
        self.assertFalse(packet_policy(True,True,False,enabled=False,budget=70).active)
        self.assertFalse(packet_policy(False,True,True,budget=70).active)

    def test_checkpoint_survives_reboot_and_every_interrupted_write(self):
        lib=library()
        lib.ScapAdaptiveCheckpoint_Save.argtypes=[ct.POINTER(Core),ct.POINTER(ct.c_float),ct.POINTER(ct.c_uint32),Write]
        lib.ScapAdaptiveCheckpoint_Save.restype=ct.c_bool
        lib.ScapAdaptiveCheckpoint_Load.argtypes=[ct.POINTER(Core),ct.POINTER(ct.c_float),ct.POINTER(ct.c_uint32),Read]
        lib.ScapAdaptiveCheckpoint_Load.restype=ct.c_bool
        learner=NativeWeightedLearner(Config(learn_gain=True));observations(learner,60)
        seed=F4(2754.777,-124.091,2754.777,124.091);store={};generation=ct.c_uint32()
        @Write
        def write(address,value):store[address]=value;return True
        @Read
        def read(address,result):
            if address not in store:return False
            result[0]=store[address];return True
        self.assertTrue(lib.ScapAdaptiveCheckpoint_Save(ct.byref(learner.core),seed,ct.byref(generation),write))
        first=store.copy(); original=list(learner.core.theta)
        learner.core.theta[1]=.6
        # Slot commit includes 40 writes; interrupt before each possible write.
        for limit in range(41):
            store.clear();store.update(first); count=[0];generation.value=1
            @Write
            def interrupted(address,value):
                count[0]+=1
                if count[0]>limit:return False
                store[address]=value;return True
            saved=lib.ScapAdaptiveCheckpoint_Save(ct.byref(learner.core),seed,ct.byref(generation),interrupted)
            restored=Core();loaded=ct.c_uint32()
            self.assertTrue(lib.ScapAdaptiveCheckpoint_Load(ct.byref(restored),seed,ct.byref(loaded),read))
            self.assertEqual(list(restored.theta),list(learner.core.theta) if saved else original)
            self.assertFalse(restored.anchor_valid)
            # A reboot must preserve accumulated evidence, not just displayed coefficients.
            # Checkpoint compacts the symmetric matrix to its upper triangle;
            # the live float accumulator can differ by rounding in the lower half.
            np.testing.assert_allclose(np.asarray(restored.fit.matrix),np.asarray(learner.core.fit.matrix),rtol=1e-6,atol=1e-6)
            for i in range(4):
                for j in range(i,4):self.assertEqual(restored.fit.matrix[i][j],learner.core.fit.matrix[i][j])
            np.testing.assert_array_equal(restored.fit.rhs,learner.core.fit.rhs)
            np.testing.assert_array_equal(restored.excitation,learner.core.excitation)
            self.assertEqual(list(restored.prior),list(learner.core.prior))
            self.assertEqual(list(restored.windows),list(learner.core.windows))
            self.assertEqual(restored.accepted,learner.core.accepted)
        wrong_seed=F4(1,2,3,4);restored=Core()
        self.assertFalse(lib.ScapAdaptiveCheckpoint_Load(ct.byref(restored),wrong_seed,ct.byref(generation),read))


if __name__=='__main__':unittest.main()
