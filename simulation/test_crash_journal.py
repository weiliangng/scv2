"""Execute the real C journal against bounded flash with interrupted operations.

Build first using simulation/build-crash-journal-test.ps1. No hardware access.
"""
import ctypes as ct
from pathlib import Path
import struct
import unittest


class Fault(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in
                ('reason', 'stalled_sources', 'tick_ms', 'adc_sequence', 'pc', 'lr', 'cfsr', 'hfsr', 'clock_hz')]


class Entry(ct.Structure):
    _fields_ = [('sequence', ct.c_uint32), ('reset_flags', ct.c_uint32),
                ('build_tag', ct.c_uint32), ('fault', Fault),
                ('reserved', ct.c_uint32*2), ('crc', ct.c_uint32), ('commit', ct.c_uint32)]


class Summary(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in ('valid', 'invalid', 'empty', 'latest_slot', 'latest_sequence')]


Read = ct.CFUNCTYPE(ct.c_bool, ct.c_uint32, ct.POINTER(Entry))
Program = ct.CFUNCTYPE(ct.c_bool, ct.c_uint32, ct.c_uint32, ct.c_uint64)
Erase = ct.CFUNCTYPE(ct.c_bool, ct.c_uint32)


class IO(ct.Structure):
    _fields_ = [('read', Read), ('program', Program), ('erase', Erase)]


class Flash:
    def __init__(self, lib):
        self.lib = lib
        self.data = bytearray(b'\xff'*4096)
        self.writes = self.erases = 0
        self.fail_after = None
        self.torn_bytes = 0
        self.lost_ack = False
        self.erase_prefix = None
        self.ecc_bad = set()
        self.hidden_programmed = set()
        self.write_addresses = set()
        self.read_callback = Read(self.read)
        self.program_callback = Program(self.program)
        self.erase_callback = Erase(self.erase)
        self.io = IO(self.read_callback, self.program_callback, self.erase_callback)

    def read(self, slot, target):
        assert 0 <= slot < 64
        if slot in self.ecc_bad:
            return False
        ct.memmove(target, bytes(self.data[slot*64:(slot+1)*64]), 64)
        return True

    def program(self, slot, word, value):
        assert 0 <= slot < 64 and 0 <= word < 8
        address = slot*64+word*8
        self.writes += 1
        if address in self.hidden_programmed:
            return False
        raw = struct.pack('<Q', value)
        if self.fail_after is not None and self.writes > self.fail_after:
            for i in range(self.torn_bytes):
                self.data[address+i] &= raw[i]
            return False
        # ECC doublewords cannot be programmed twice, even to the same value.
        assert address not in self.write_addresses
        assert self.data[address:address+8] == b'\xff'*8
        self.data[address:address+8] = raw
        self.write_addresses.add(address)
        return not self.lost_ack or word != 7

    def erase(self, page):
        assert page in (0, 1)
        self.erases += 1
        size = 2048 if self.erase_prefix is None else self.erase_prefix
        self.data[page*2048:page*2048+size] = b'\xff'*size
        self.write_addresses = {a for a in self.write_addresses if not page*2048 <= a < page*2048+size}
        self.ecc_bad = {s for s in self.ecc_bad if not page*32 <= s < (page+1)*32}
        return self.erase_prefix is None

    def append(self, sequence, reason=1):
        entry = Entry(sequence=sequence, reset_flags=0x20000000, build_tag=0x12345678,
                      fault=Fault(reason=reason, tick_ms=sequence*20, clock_hz=96000000))
        return self.lib.CrashJournal_Append(ct.byref(self.io), ct.byref(entry))

    def scan(self):
        s = Summary()
        self.lib.CrashJournal_Scan(ct.byref(self.io), ct.byref(s))
        return s

    def entries(self):
        result = []
        for i in range(65):
            entry = Entry()
            if not self.lib.CrashJournal_ReadNewest(ct.byref(self.io), i, ct.byref(entry)):
                break
            result.append(entry.sequence)
        return result


class CrashJournalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = ct.CDLL(str(Path(__file__).resolve().parents[1]/'build/crash-journal-test/crash_journal.dll'))
        cls.lib.CrashJournal_Scan.argtypes = [ct.POINTER(IO), ct.POINTER(Summary)]
        cls.lib.CrashJournal_Append.argtypes = [ct.POINTER(IO), ct.POINTER(Entry)]
        cls.lib.CrashJournal_Append.restype = ct.c_int
        cls.lib.CrashJournal_ReadNewest.argtypes = [ct.POINTER(IO), ct.c_uint32, ct.POINTER(Entry)]
        cls.lib.CrashJournal_ReadNewest.restype = ct.c_bool
        cls.lib.HostJournal_SetIo.argtypes = [ct.POINTER(IO)]
        cls.lib.HostJournal_Reset.argtypes = [ct.c_uint32, ct.c_uint32]
        cls.lib.AppDiagnostics_RecordWatchdog.argtypes = [ct.c_uint32]
        cls.lib.AppDiagnostics_ReadPreviousFault.argtypes = [ct.POINTER(Fault)]
        cls.lib.AppDiagnostics_ReadPreviousFault.restype = ct.c_uint32
        cls.lib.HostGuard_Probe.argtypes = [ct.c_uint32, ct.c_int]
        cls.lib.HostGuard_Probe.restype = ct.c_uint32
        cls.lib.AppDiagnostics_StackTaskName.argtypes = [ct.c_uint32]
        cls.lib.AppDiagnostics_StackTaskName.restype = ct.c_char_p

    def test_stack_guard_leaves_intact_task_boundaries_running(self):
        flash = self.boot_fixture()
        for task in range(8):
            self.assertEqual(self.lib.HostGuard_Probe(task, -1), 0)
        self.assertEqual(flash.writes, 0)
        self.assertEqual(flash.scan().valid, 0)

    def test_real_freertos_macro_and_hook_detect_each_word_and_identify_each_task(self):
        names = [b'default/watchdog', b'USB TX', b'telemetry', b'control', b'CLI', b'UART RX', b'idle']
        for task in range(1, 8):
            for word in range(4):
                with self.subTest(task=task, word=word):
                    flash = self.boot_fixture()
                    self.assertEqual(self.lib.HostGuard_Probe(task, word), 1)
                    self.assertEqual(flash.writes, 0)  # no flash from hook/context switch
                    fault = Fault()
                    self.assertTrue(self.lib.AppDiagnostics_ReadPreviousFault(ct.byref(fault)))
                    self.assertEqual((fault.reason, fault.stalled_sources), (4, 1 << (task-1)))
                    self.assertEqual(self.lib.AppDiagnostics_StackTaskName(fault.stalled_sources), names[task-1])
                    self.lib.HostJournal_Reset(1, 0)
                    self.assertEqual(flash.entries(), [1])
                    self.lib.HostJournal_Reset(0, 1)
                    self.assertTrue(self.lib.AppDiagnostics_ReadPreviousFault(ct.byref(fault)))
                    self.assertEqual((fault.reason, fault.stalled_sources), (4, 1 << (task-1)))

    def test_stack_guard_unknown_task_and_unreadable_name_are_safe(self):
        flash = self.boot_fixture()
        self.assertEqual(self.lib.HostGuard_Probe(0, 0), 1)
        fault = Fault()
        self.assertTrue(self.lib.AppDiagnostics_ReadPreviousFault(ct.byref(fault)))
        self.assertEqual((fault.reason, fault.stalled_sources), (4, 0))
        self.assertEqual(self.lib.AppDiagnostics_StackTaskName(0), b'unknown')
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.entries(), [1])

    def boot_fixture(self):
        flash = Flash(self.lib)
        self.lib.HostJournal_SetIo(ct.byref(flash.io))
        self.lib.HostJournal_Reset(0, 1)
        return flash

    def test_boot_automatically_saves_once_and_survives_cold_recovery(self):
        flash = self.boot_fixture()
        self.lib.AppDiagnostics_RecordWatchdog(4)
        self.assertEqual(flash.writes, 0)  # fault context only touches SRAM
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.entries(), [1])
        before = flash.writes, flash.erases
        for _ in range(50):
            self.lib.HostJournal_Reset(1, 0)
        self.assertEqual((flash.writes, flash.erases), before)
        self.lib.HostJournal_Reset(0, 1)  # all SRAM lost, flash remains
        fault = Fault()
        self.assertTrue(self.lib.AppDiagnostics_ReadPreviousFault(ct.byref(fault)))
        self.assertEqual((fault.reason, fault.stalled_sources), (1, 4))
        self.lib.AppDiagnostics_RecordWatchdog(2)
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.entries(), [2, 1])

    def test_boot_has_three_attempt_limit_and_new_fault_rearms_it(self):
        flash = self.boot_fixture()
        self.lib.AppDiagnostics_RecordWatchdog(4)
        flash.fail_after = 0
        for _ in range(20):
            self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.writes, 3*32)  # each append tries at most one page
        self.assertEqual(self.lib.AppDiagnostics_JournalAttempts(), 3)
        self.assertEqual(self.lib.AppDiagnostics_JournalSaveResult(), 5)
        self.lib.HostJournal_Reset(0, 0)
        flash.fail_after = None
        self.lib.AppDiagnostics_RecordWatchdog(2)
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.entries(), [1])

    def test_boot_retry_after_commit_ack_loss_is_idempotent(self):
        flash = self.boot_fixture()
        self.lib.AppDiagnostics_RecordWatchdog(4)
        flash.lost_ack = True
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(self.lib.AppDiagnostics_JournalSaveResult(), 2)
        self.assertEqual(flash.writes, 8)
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(self.lib.AppDiagnostics_JournalSaveResult(), 1)
        self.assertEqual(flash.writes, 8)

    def test_raw_hardware_watchdog_is_saved_once_and_normal_boots_do_not_log(self):
        flash = self.boot_fixture()
        for _ in range(4):
            self.lib.HostJournal_Reset(0, 1)
        self.assertEqual(flash.writes, 0)
        self.lib.HostJournal_Reset(1, 0)
        self.lib.HostJournal_Reset(1, 0)
        self.assertEqual(flash.entries(), [1])
        fault = Fault()
        self.assertTrue(self.lib.AppDiagnostics_ReadPreviousFault(ct.byref(fault)))
        self.assertEqual(fault.reason, 3)

    def test_fixed_capacity_rotation_and_order(self):
        flash = Flash(self.lib)
        self.assertEqual(ct.sizeof(Entry), 64)
        for n in range(1, 201):
            self.assertEqual(flash.append(n), 0)
            s = flash.scan()
            self.assertLessEqual(s.valid, 64)
            self.assertEqual(s.latest_sequence, n)
            self.assertEqual(len(flash.data), 4096)
        self.assertEqual(flash.entries(), list(range(200, 160, -1)))
        self.assertEqual(flash.erases, 5)

    def test_every_doubleword_and_torn_prefix_keeps_old_record(self):
        for completed in range(8):
            for torn in range(8):
                with self.subTest(completed=completed, torn=torn):
                    flash = Flash(self.lib)
                    self.assertEqual(flash.append(1), 0)
                    flash.fail_after = flash.writes+completed
                    flash.torn_bytes = torn
                    self.assertEqual(flash.append(2), 2)
                    self.assertEqual(flash.scan().latest_sequence, 1)
                    flash.fail_after = None
                    self.assertEqual(flash.append(2), 0)
                    self.assertEqual(flash.entries(), [2, 1])

    def test_commit_ack_loss_retry_never_writes_twice(self):
        flash = Flash(self.lib)
        flash.append(1)
        flash.lost_ack = True
        self.assertEqual(flash.append(2), 2)
        self.assertEqual(flash.scan().latest_sequence, 2)
        before = flash.writes, flash.erases
        for _ in range(20):
            self.assertEqual(flash.append(2), 1)
        self.assertEqual((flash.writes, flash.erases), before)

    def test_interrupted_page_erases_preserve_latest_and_retry_full_erase(self):
        for prefix in (0, 1, 8, 64, 1024, 2047, 2048):
            with self.subTest(prefix=prefix):
                flash = Flash(self.lib)
                for n in range(1, 65):
                    flash.append(n)
                flash.erase_prefix = prefix
                self.assertEqual(flash.append(65), 2)
                self.assertEqual(flash.scan().latest_sequence, 64)
                flash.erase_prefix = None
                self.assertEqual(flash.append(65), 0)
                self.assertEqual(flash.entries(), list(range(65, 32, -1)))

    def test_crc_commit_and_ecc_errors_are_not_valid_or_reprogrammable(self):
        for byte in range(64):
            flash = Flash(self.lib)
            flash.append(1)
            flash.append(2)
            flash.data[64+byte] ^= 1
            self.assertEqual(flash.scan().latest_sequence, 1)
            self.assertEqual(flash.append(3), 0)
            self.assertEqual(flash.entries(), [3, 1])
        flash = Flash(self.lib)
        flash.append(1)
        flash.ecc_bad.add(1)
        self.assertEqual(flash.append(2), 0)
        self.assertEqual(flash.scan().invalid, 1)

    def test_all_ones_with_programmed_ecc_is_skipped_after_first_word_failure(self):
        flash = Flash(self.lib)
        flash.hidden_programmed.add(0)
        self.assertEqual(flash.append(1), 0)
        self.assertEqual(flash.scan().latest_slot, 1)
        self.assertEqual(flash.append(2), 0)
        self.assertEqual(flash.entries(), [2, 1])

    def test_sequence_wrap_and_stale_events(self):
        flash = Flash(self.lib)
        for n in (0xfffffffe, 0xffffffff, 1, 2):
            self.assertEqual(flash.append(n), 0)
        self.assertEqual(flash.entries(), [2, 1, 0xffffffff, 0xfffffffe])
        before = flash.writes, flash.erases
        self.assertEqual(flash.append(1), 3)
        self.assertEqual(flash.append(2, reason=2), 3)
        self.assertEqual(flash.append(0), 3)
        self.assertEqual((flash.writes, flash.erases), before)


if __name__ == '__main__':
    unittest.main()
