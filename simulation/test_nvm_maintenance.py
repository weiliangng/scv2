"""Exercise production nvm_eeprom.c; RTOS, clock and flash I/O are host stubs."""
import ctypes as ct
from pathlib import Path
import unittest


class NvmMaintenance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = ct.CDLL(str(Path(__file__).resolve().parents[1] /
                              'build/nvm-test/nvm_test.dll'))
        for name in ('TryBeginTransaction', 'IsBusy', 'FlashProgress',
                     'FlashRefreshAllowed', 'WriteU32'):
            getattr(cls.lib, 'NvmEeprom_' + name).restype = ct.c_bool
        cls.lib.Host_Quiet.argtypes = [ct.c_uint32, ct.c_float]
        cls.lib.Host_Quiet.restype = ct.c_bool

    def setUp(self):
        self.lib.Host_Reset()

    def test_requires_safe_outputs_and_task_context(self):
        for key, value in ((0, 2), (2, 1), (3, 1), (5, 1), (6, 1)):
            with self.subTest(key=key):
                self.lib.Host_Reset()
                self.lib.Host_Set(key, value)
                self.assertFalse(self.lib.NvmEeprom_TryBeginTransaction())

    def test_owner_and_nested_exclusion(self):
        self.assertFalse(self.lib.NvmEeprom_WriteU32(1, 2))
        self.assertFalse(self.lib.NvmEeprom_FlashProgress())
        self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
        self.assertFalse(self.lib.NvmEeprom_TryBeginTransaction())
        self.lib.Host_Set(1, 2)
        self.assertFalse(self.lib.NvmEeprom_FlashRefreshAllowed())
        self.assertFalse(self.lib.NvmEeprom_WriteU32(1, 2))

    def test_cooperates_at_bounded_intervals(self):
        self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertEqual(self.lib.Host_Get(0), 1)
        self.assertEqual(self.lib.Host_Get(1), 1)
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertEqual(self.lib.Host_Get(0), 1)
        self.lib.Host_Set(4, 192000)
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertEqual(self.lib.Host_Get(0), 2)
        self.assertTrue(self.lib.NvmEeprom_WriteU32(1, 2))
        self.assertEqual(self.lib.Host_Get(3), 1)

    def test_cli_does_not_manufacture_control_progress(self):
        self.lib.Host_Set(1, 2)
        self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertEqual(self.lib.Host_Get(0), 1)
        self.assertEqual(self.lib.Host_Get(1), 0)

    def test_budget_expiry_latches_failure_once_and_stops_feeding(self):
        self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
        self.lib.Host_Set(4, 24000000)
        self.assertFalse(self.lib.NvmEeprom_FlashProgress())
        self.assertFalse(self.lib.NvmEeprom_FlashRefreshAllowed())
        self.assertFalse(self.lib.NvmEeprom_WriteU32(1, 2))
        self.assertFalse(self.lib.NvmEeprom_FlashProgress())
        self.assertEqual(self.lib.Host_Get(2), 1)
        self.assertEqual(self.lib.Host_Get(3), 0)

    def test_cycle_counter_wrap(self):
        self.lib.Host_Set(4, 0xffffffff - 96000)
        self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
        self.lib.Host_Set(4, 192000)
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertTrue(self.lib.NvmEeprom_FlashRefreshAllowed())

    def test_output_or_watchdog_failure_aborts(self):
        for key in (2, 6):
            with self.subTest(key=key):
                self.lib.Host_Reset()
                self.assertTrue(self.lib.NvmEeprom_TryBeginTransaction())
                self.lib.Host_Set(key, 1)
                self.assertFalse(self.lib.NvmEeprom_FlashProgress())
                self.assertEqual(self.lib.Host_Get(2), 1)

    def test_boot_flash_progress_needs_no_rtos(self):
        self.lib.Host_Set(0, 0)
        self.assertTrue(self.lib.NvmEeprom_FlashProgress())
        self.assertFalse(self.lib.NvmEeprom_FlashRefreshAllowed())
        self.assertEqual(self.lib.Host_Get(0), 0)

    def test_quiet_requires_continuous_three_seconds(self):
        for tick in range(3000):
            self.assertFalse(self.lib.Host_Quiet(tick, 9.99))
        self.assertTrue(self.lib.Host_Quiet(3000, -9.99))
        self.assertTrue(self.lib.Host_Quiet(3001, 0))

    def test_load_excursion_invalid_or_measurement_gap_restarts_quiet(self):
        for power, gap in ((10, 1), (-10, 1), (50, 1), (-50, 1),
                           (float('nan'), 1), (float('inf'), 1), (0, 6)):
            with self.subTest(power=power, gap=gap):
                self.lib.Host_Reset()
                for tick in range(3001):
                    self.lib.Host_Quiet(tick, 0)
                self.assertFalse(self.lib.Host_Quiet(3000 + gap, power))
                self.assertFalse(self.lib.Host_Quiet(3001 + gap, 0))
                for tick in range(3002 + gap, 6001 + gap):
                    self.lib.Host_Quiet(tick, 0)
                self.assertTrue(self.lib.Host_Quiet(6001 + gap, 0))

    def test_quiet_timer_wrap(self):
        start = 0xffffffff - 1500
        for elapsed in range(3000):
            self.assertFalse(self.lib.Host_Quiet((start + elapsed) & 0xffffffff, 0))
        self.assertTrue(self.lib.Host_Quiet((start + 3000) & 0xffffffff, 0))


if __name__ == '__main__':
    unittest.main()
