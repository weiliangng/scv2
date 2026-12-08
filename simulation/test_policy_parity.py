"""Stateful parity against the extracted firmware policy, when its host DLL exists.

Build with simulation/build-policy-test.ps1. The electrical plant and fast path
remain Python models; this checks the actual HAL-free C slow policy.
"""
import ctypes as ct
import hashlib
import json
from pathlib import Path
import random
import unittest

from scv2_sim.model import Scv2Policy


class State(ct.Structure):
    _fields_ = [('burst', ct.c_bool), ('state', ct.c_int)]


class Output(ct.Structure):
    _fields_ = [('pset', ct.c_float), ('allowed', ct.c_bool)]


DLL = Path(__file__).resolve().parents[1] / 'build/policy-test/scap_power_policy.dll'


@unittest.skipUnless(DLL.exists(), 'Build the host C policy DLL first')
class NativeParityTests(unittest.TestCase):
    def test_stateful_policy_matches_c_for_legacy_and_pi(self):
        root = Path(__file__).resolve().parents[1]
        for name, digest in json.loads(DLL.with_name('source-hashes.json').read_text()).items():
            self.assertEqual(hashlib.sha256((root/name).read_bytes()).hexdigest(), digest,
                             'Stale host DLL; rerun simulation/build-policy-test.ps1')
        lib = ct.CDLL(str(DLL))
        lib.ScapPowerPolicy_Reset.argtypes = [ct.POINTER(State)]
        lib.ScapPowerPolicy_Step.argtypes = [ct.POINTER(State), ct.c_float,
            ct.c_uint16, ct.c_float, ct.c_bool, ct.c_bool, ct.c_bool,
            ct.c_bool, ct.c_float]
        lib.ScapPowerPolicy_Step.restype = Output
        rng = random.Random(17)
        names = ['unseeded', 'charging', 'after_charge', 'discharging', 'after_discharge']
        for adaptive in (False, True):
            native = State()
            lib.ScapPowerPolicy_Reset(ct.byref(native))
            python = Scv2Policy()
            # Exercise exact Schmitt/energy boundaries and retained burst state,
            # then changing headroom, latched DIR, trim and source resets.
            cases = [(80., e, load, d, True, True, True, 7.)
                     for load in (70., 53., 50., 55., 200.)
                     for e in (30, 50, 20, 10, 50, 60, 19, 51)
                     for d in (False, True)]
            cases += [(80., rng.randrange(61), rng.choice([50., 53., 55., 70., 200.]),
                       bool(rng.getrandbits(1)), bool(rng.getrandbits(1)),
                       bool(rng.getrandbits(1)), rng.random() > .02,
                       float(rng.randrange(-25, 26))) for _ in range(20000)]
            for budget, energy, load, direction, charge, discharge, fresh, trim in cases:
                if fresh:
                    got = lib.ScapPowerPolicy_Step(ct.byref(native), budget, energy,
                        load, direction, charge, discharge, adaptive, trim)
                else:
                    lib.ScapPowerPolicy_Reset(ct.byref(native))
                    got = Output(0., False)  # resolver NO_SOURCE command
                expected = python.step(budget, energy, fresh, load, direction,
                    charge, discharge, trim=trim if adaptive else None)
                self.assertEqual((got.pset, got.allowed), expected)
                self.assertEqual(native.burst, python.burst)
                self.assertEqual(names[native.state], python.state)


if __name__ == '__main__':
    unittest.main()
