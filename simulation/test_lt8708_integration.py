"""Actual local-only runtime linked to fake peripherals and EEPROM."""
import ctypes as ct
from pathlib import Path
import unittest
import math
DLL=Path(__file__).resolve().parents[1]/'build/lt8708-test/integration.dll'
class FastLeg(ct.Structure):
    _fields_=[(k,ct.c_float) for k in ('a','b','c','ratio','r_lo','r_hi')]+[('valid',ct.c_uint32)]
class IntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c=ct.CDLL(str(DLL))
        cls.c.Test_Run.argtypes=[ct.c_uint,ct.c_uint,ct.c_float,ct.c_float,ct.c_float]
        cls.c.Test_Inverse.argtypes=[ct.POINTER(FastLeg),ct.c_int,ct.c_float,ct.c_float,ct.c_float,ct.POINTER(ct.c_int),ct.POINTER(ct.c_int)]
        cls.c.Test_Inverse.restype=ct.c_float
        cls.c.Test_LiveDac.argtypes=[ct.c_float,ct.c_int,ct.c_uint];cls.c.Test_LiveDac.restype=ct.c_float
        cls.c.Test_Energy.argtypes=[ct.c_float,ct.c_uint]
        cls.c.Test_Frame.argtypes=[ct.c_char_p,ct.c_uint,ct.c_uint]
        cls.c.Test_Trim.restype=ct.c_float
        cls.c.Test_StaleFallback.restype=ct.c_float
    def test_both_lower_ratio_gates_removed_without_calibration_change(self):
        self.assertEqual(self.c.Test_RangeKeepsCalibration(),1)
        self.c.Test_LowVoltage.argtypes=[ct.c_float,ct.c_int]
        for charge in (0,1):
            for vc in (5.,8.,11.7,14.1):self.assertEqual(self.c.Test_LowVoltage(vc,charge),1)
            self.assertEqual(self.c.Test_LowVoltage(.5,charge),0)

    def test_inverse_is_direct_signed_power_balance(self):
        for charge in (False,True):
            p=FastLeg(-8,5.2,.015,20/24,.4,1.15,1)
            bus=(1 if charge else -1)*3.
            ok,limited=ct.c_int(),ct.c_int()
            dac=self.c.Test_Inverse(ct.byref(p),charge,bus,20,24,ct.byref(ok),ct.byref(limited))
            io=abs(bus)/(20/24)
            self.assertTrue(ok.value);self.assertFalse(limited.value)
            self.assertAlmostEqual(dac,2048+1024*((abs(bus)-p.b-p.c*io*io/24)/p.a),places=3)
            for invalid in (FastLeg(-8,5.2,0,20/24,.4,1.15,0),FastLeg(-8,5.2,0,.9,.4,1.15,1),FastLeg(math.nan,5.2,0,20/24,.4,1.15,1)):
                self.c.Test_Inverse(ct.byref(invalid),charge,bus,20,24,ct.byref(ok),ct.byref(limited));self.assertFalse(ok.value)
        self.c.Test_Inverse(ct.byref(p),1,30,20,24,ct.byref(ok),ct.byref(limited))
        self.assertTrue(ok.value);self.assertTrue(limited.value)
    def test_no_referee_fit_gate_pi_and_local_checkpoint(self):
        self.c.Test_Init()
        # No reference windows exist. A locked local model is usable even with
        # stale referee feedback; board source/safety policy still owns SWEN.
        for phase in (0,1,3,4):
            self.assertAlmostEqual(self.c.Test_LiveDac(3,1,phase),2329.6,places=2)
            self.assertAlmostEqual(self.c.Test_LiveDac(-3,0,phase),2329.6,places=2)
        self.assertEqual(self.c.Test_Flags()&2048,2048)
        for _ in range(5):self.c.Test_Energy(40,100)
        self.assertGreater(self.c.Test_Trim(),0)
        self.c.Test_PiEnabled(0);self.assertEqual(self.c.Test_Trim(),0)
        self.c.Test_PiEnabled(1)
        self.assertEqual(self.c.Test_StaleFallback(40),1234.)
        for d in (0,1):
            buf=ct.create_string_buffer(640);self.assertGreater(self.c.Test_Frame(buf,640,d),0)
            self.assertEqual(len(buf.value.decode().strip().split(',')),51)
        self.assertEqual(self.c.Test_Save(-1),1);self.assertEqual(self.c.Test_Save(-1),1)
        self.c.Test_Corrupt(32);self.assertEqual(self.c.Test_Restore(),1)
        self.c.Test_Corrupt(32);self.assertEqual(self.c.Test_Restore(),2)
        self.assertEqual(self.c.Test_Save(5),0);self.assertEqual(self.c.Test_Restore(),2)
        self.c.Test_ChangeCalibration();self.assertEqual(self.c.Test_Restore(),0)
        self.c.Test_OldCheckpoint();self.assertEqual(self.c.Test_Restore(),0)
        self.c.Test_ResetRequest();self.assertTrue(self.c.Test_Flags()&16)
        self.c.Test_LocalTick();self.assertEqual(self.c.Test_Locks(),0)
if __name__=='__main__':unittest.main()
