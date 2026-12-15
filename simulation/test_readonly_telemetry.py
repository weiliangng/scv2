"""Exercise the historical offline D1 formatter: units, eligibility, bounded and invalid data."""
import ctypes as ct
import unittest
from scv2_sim.native import library


class Evidence(ct.Structure):
    _fields_ = [('excitation', (ct.c_float * 3) * 2),
                ('windows', ct.c_uint32 * 2), ('accepted', ct.c_uint32), ('rejected', ct.c_uint32),
                ('gain_excitation', ct.c_float), ('min_on_s', ct.c_float),
                ('max_sigma_a', ct.c_float), ('window_ms', ct.c_uint32),
                ('sigma', ct.c_float), ('residual', ct.c_float), ('weight', ct.c_float),
                ('rejection', ct.c_uint32)]


class ReadonlyTelemetryTests(unittest.TestCase):
    def setUp(self):
        self.format = library().ScapReadonly_Format
        self.format.argtypes = [ct.c_void_p, ct.c_size_t, ct.POINTER(Evidence),
                               ct.c_uint32, ct.c_uint32, ct.POINTER(ct.c_uint32), ct.c_uint32]
        self.format.restype = ct.c_size_t
        self.e = Evidence()
        self.e.gain_excitation = .6
        self.e.min_on_s = .05
        self.e.max_sigma_a = .5
        self.e.window_ms = 600
        self.e.sigma = .75
        self.e.residual = -.125
        self.e.weight = 1.25

    def record(self, size=288):
        out = ct.create_string_buffer(size)
        before = bytes(self.e)
        n = self.format(out, size, ct.byref(self.e), 1000, 0x12345678,
                        (ct.c_uint32 * 3)(0x003A000E, 0x35354B13, 0x32303432), 0x40000000)
        self.assertEqual(bytes(self.e), before)  # read-only, including rejected/truncated output
        self.assertEqual(n, len(out.value))
        return out.value.decode()

    def test_units_identity_and_direction_specific_gain_gate(self):
        # Charge at one mean: 2 A but zero spread. Discharge: -3 +/- 1 A.
        self.e.excitation[0][:] = [10, 20, 40]
        self.e.excitation[1][:] = [10, -30, 100]
        self.e.windows[:] = [100, 5]
        parts = self.record().strip().split(',')
        self.assertEqual(len(parts), 22)
        self.assertEqual(parts[:5], ['D1', '1000', '12345678',
                                    '003A000E35354B1332303432', '40000000'])
        self.assertEqual(list(map(int, parts[9:15])), [2000000, 0, -3000000, 1000000, 600000, 2])
        self.assertEqual(list(map(int, parts[16:])), [750, -125, 1250000, 600, 50000, 500000])
        self.e.windows[1] = 4
        self.assertEqual(self.record().strip().split(',')[14], '0')

    def test_no_evidence_never_claims_eligible_or_emits_nan(self):
        parts = self.record().strip().split(',')
        self.assertEqual(parts[9:13], ['0'] * 4)
        self.assertEqual(parts[14], '0')
        self.e.excitation[0][:] = [1, float('nan'), 1]
        parts = self.record().strip().split(',')
        self.assertEqual(parts[9:11], ['-2147483648'] * 2)
        self.assertEqual(parts[14], '0')

    def test_worst_case_fits_and_truncation_does_not_emit_partial_record(self):
        self.e.accepted = self.e.rejected = 0xFFFFFFFF
        self.e.windows[:] = [0xFFFFFFFF, 0xFFFFFFFF]
        self.e.rejection = self.e.window_ms = 0xFFFFFFFF
        for name in ('sigma', 'residual', 'weight', 'gain_excitation', 'min_on_s', 'max_sigma_a'):
            setattr(self.e, name, -3e30)
        self.e.excitation[0][:] = [1, 1e10, 1e30]
        self.e.excitation[1][:] = [1, -1e10, 1e30]
        line = self.record()
        self.assertTrue(line.endswith('\r\n'))
        self.assertLess(len(line), 288)
        self.assertEqual(self.record(32), '')


if __name__ == '__main__':
    unittest.main()
