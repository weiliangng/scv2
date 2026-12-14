import ctypes as ct
import unittest
from scv2_sim.model import Config
from scv2_sim.native import NativeEnergyPI

class PiSwitchTests(unittest.TestCase):
    def test_off_suppresses_proportional_integral_and_hold_then_restarts(self):
        p=NativeEnergyPI(Config());p.observation(30,.1,True)
        for _ in range(10):p.observation(35,.1,True)
        self.assertGreater(p.z,0)
        p.lib.ScapEnergyPi_SetEnabled(ct.byref(p.core),False)
        for energy in (0,60,35,20)*20:
            p.lib.ScapEnergyPi_Hold(ct.byref(p.core),-5)
            p.observation(energy,.1,True)
            self.assertEqual((p.z,p.trim,p.preview(energy)),(0,0,0))
        p.lib.ScapEnergyPi_SetEnabled(ct.byref(p.core),True)
        self.assertEqual(p.z,0)
        self.assertAlmostEqual(p.preview(35),5)
        p.observation(35,.1,True)
        self.assertAlmostEqual(p.z,.2,places=5)

if __name__=='__main__':unittest.main()
