"""Host tests for the primary agent's shared telemetry/USB pump design.

Build first:
  powershell -NoProfile -ExecutionPolicy Bypass -File simulation/build-comm-test.ps1
No hardware is used. The DLL links the real task_dbg_over_usb.c,
usbd_cdc_if.c and telemetry_uart.c. The real usb_cli.c is not linked because it
pulls the full HAL/control firmware; UsbCli_OnRx is a capacity-controlled mock,
so the actual CDC adapter's pending/re-arm path is exercised while the real CLI
stream admission remains a static-review item.
"""
from __future__ import annotations

import ctypes as ct
import json
import re
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "build" / "comm-test" / "comm_test.dll"


class DbgStats(ct.Structure):
    _fields_ = [
        ("cli_bytes_queued", ct.c_uint32),
        ("telemetry_records_queued", ct.c_uint32),
        ("telemetry_records_dropped", ct.c_uint32),
        ("telemetry_bytes_queued", ct.c_uint32),
        ("usb_disconnect_count", ct.c_uint32),
    ]


class UartStats(ct.Structure):
    _fields_ = [
        ("records_queued", ct.c_uint32),
        ("records_dropped", ct.c_uint32),
        ("bytes_queued", ct.c_uint32),
    ]


def load_library() -> ct.CDLL:
    if not LIB.exists():
        raise unittest.SkipTest(f"Build the communications host test first: {LIB}")
    lib = ct.CDLL(str(LIB))
    lib.HostComm_SetConfigured.argtypes = [ct.c_uint32]
    lib.HostComm_OnSessionEnd.argtypes = []
    lib.HostComm_OnSessionEnd.restype = None
    lib.HostComm_SetClass.argtypes = [ct.c_uint32]
    lib.HostComm_SetTxState.argtypes = [ct.c_uint32]
    lib.HostComm_SetClassBusy.argtypes = [ct.c_uint32]
    lib.HostComm_Wait.argtypes = [ct.c_uint32]
    lib.HostComm_WriteCli.argtypes = [ct.c_char_p, ct.c_uint16]
    lib.HostComm_TryTelemetry.argtypes = [ct.c_char_p, ct.c_uint16]
    lib.HostComm_TryTelemetry.restype = ct.c_uint32
    lib.HostComm_GetStats.argtypes = [ct.POINTER(DbgStats)]
    lib.HostComm_GetStatsSinceReset.argtypes = [ct.POINTER(DbgStats)]
    for name in ("HostComm_AssertCount", "HostComm_NotifyBits", "HostComm_NotifyWaits",
                 "HostComm_CriticalNesting", "HostComm_TxCount", "HostComm_RearmCount",
                 "HostComm_TxInsideCritical", "HostComm_RearmInsideCritical",
                 "HostComm_LastTxLen", "HostComm_TxPointerLen", "HostComm_CliCalls",
                 "HostComm_CliLen", "HostComm_CliDrain"):
        getattr(lib, name).restype = ct.c_uint32
    lib.HostComm_CliSetSpace.argtypes = [ct.c_uint32]
    lib.HostComm_CliBytes.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostComm_CliBytes.restype = ct.c_uint32
    lib.HostComm_LastTxBytes.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostComm_LastTxBytes.restype = ct.c_uint32
    lib.HostComm_TxPointerByte.argtypes = [ct.c_uint32]
    lib.HostComm_TxPointerByte.restype = ct.c_uint32
    lib.HostComm_FillUserRx.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostComm_UserRxBytes.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostComm_UserRxBytes.restype = ct.c_uint32
    lib.HostComm_CdcReceive.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostComm_CdcReceive.restype = ct.c_int8
    lib.HostComm_CdcReceiveUserRx.argtypes = [ct.c_uint32]
    lib.HostComm_CdcReceiveUserRx.restype = ct.c_int8
    lib.HostComm_UserRx.restype = ct.c_void_p
    lib.HostD1_Format.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostD1_Format.restype = ct.c_uint32
    lib.HostUart_LastBytes.argtypes = [ct.c_char_p, ct.c_uint32]
    lib.HostUart_LastBytes.restype = ct.c_uint32
    lib.HostUart_GetStats.argtypes = [ct.POINTER(UartStats)]
    lib.HostTelemetry_TryWrite.argtypes = [ct.c_char_p, ct.c_uint16]
    lib.HostTelemetry_TryWrite.restype = ct.c_uint32
    lib.HostTelemetry_TryWritePair.argtypes = [ct.c_char_p, ct.c_uint16, ct.c_char_p, ct.c_uint16]
    lib.HostTelemetry_TryWritePair.restype = ct.c_uint32
    return lib


class CommMemoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.lib = load_library()

    def setUp(self) -> None:
        self.lib.HostComm_Reset()
        self.lib.HostUart_Reset()

    def stats(self) -> DbgStats:
        value = DbgStats()
        self.lib.HostComm_GetStatsSinceReset(ct.byref(value))
        return value

    def uart_stats(self) -> UartStats:
        value = UartStats()
        self.lib.HostUart_GetStats(ct.byref(value))
        return value

    def last_tx(self) -> bytes:
        buf = ct.create_string_buffer(512)
        n = self.lib.HostComm_LastTxBytes(buf, len(buf))
        return bytes(buf.raw[:n])

    def uart_last(self) -> bytes:
        buf = ct.create_string_buffer(1024)
        n = self.lib.HostUart_LastBytes(buf, len(buf))
        return bytes(buf.raw[:n])

    def complete_and_service(self) -> None:
        self.lib.HostComm_CompleteUsb()
        self.lib.HostComm_Service()

    def test_uart_dma_ownership_busy_and_pair(self) -> None:
        first = b"T2,first" + b"x" * 42
        self.assertEqual(self.lib.HostTelemetry_TryWrite(first, len(first)), 1)
        self.assertEqual(self.uart_last(), first)
        self.assertEqual(self.uart_stats().records_queued, 1)

        self.assertEqual(self.lib.HostTelemetry_TryWrite(b"second", 6), 0)
        self.assertEqual(self.uart_last(), first)
        self.assertEqual(self.uart_stats().records_dropped, 1)

        self.lib.HostUart_Complete()
        self.assertEqual(self.lib.HostTelemetry_TryWrite(b"third", 5), 1)
        self.assertEqual(self.uart_last(), b"third")
        self.assertEqual(self.uart_stats().records_queued, 2)

        self.lib.HostUart_Reset()
        a = b"T2," + b"a" * 100
        b = b"D1," + b"b" * 50
        self.assertEqual(self.lib.HostTelemetry_TryWritePair(a, len(a), b, len(b)), 1)
        self.assertEqual(self.uart_last(), a + b)
        self.assertEqual(self.uart_stats().records_queued, 2)

        self.lib.HostUart_Reset()
        before = self.uart_last()
        self.assertEqual(self.lib.HostTelemetry_TryWritePair(b"x" * 700, 700, b"y" * 300, 300), 0)
        self.assertEqual(self.uart_last(), before)
        self.assertEqual(self.uart_stats().records_dropped, 2)

    def test_usb_cli_priority_and_complete_record_split(self) -> None:
        self.lib.HostComm_WriteCli(b"CLI\n", 4)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), b"CLI\n")
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.complete_and_service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)

        self.assertEqual(self.lib.HostComm_TryTelemetry(b"TEL\n", 4), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), b"TEL\n")
        self.assertEqual(self.lib.HostComm_TxCount(), 2)

        self.lib.HostComm_Reset()
        record = b"A" * 899 + b"\n"
        self.assertEqual(self.lib.HostComm_TryTelemetry(record, len(record)), 1)
        self.lib.HostComm_Service()
        first = self.last_tx()
        self.assertEqual(len(first), 512)
        self.assertEqual(first, record[:512])

        self.lib.HostComm_WriteCli(b"CMD\n", 4)
        self.lib.HostComm_CompleteUsb()
        self.lib.HostComm_Service()
        second = self.last_tx()
        self.assertEqual(second, record[512:])
        self.assertTrue(second.endswith(b"\n"))

        self.complete_and_service()
        third = self.last_tx()
        self.assertEqual(third, b"CMD\n")
        self.assertEqual(first + second + third, record + b"CMD\n")

    def test_wire_newline_separator(self) -> None:
        self.lib.HostComm_WriteCli(b"scv2> ", 6)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), b"scv2> ")
        count = self.lib.HostComm_TxCount()
        self.complete_and_service()
        self.assertEqual(self.lib.HostComm_TxCount(), count)
        self.assertEqual(self.lib.HostComm_TryTelemetry(b"T2,x\n", len(b"T2,x\n")), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), b"\r\nT2,x\n")

    def test_stale_completion_and_busy_retry_do_not_overwrite(self) -> None:
        first = b"A" * 100
        second = b"B" * 100
        self.assertEqual(self.lib.HostComm_TryTelemetry(first, len(first)), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), first)
        pointer_before = bytes(self.lib.HostComm_TxPointerByte(i) for i in range(100))
        self.assertEqual(pointer_before, first)

        self.assertEqual(self.lib.HostComm_TryTelemetry(second, len(second)), 1)
        self.lib.HostComm_NotifyTxComplete()  # stale: TxState is still busy
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.assertEqual(self.lib.HostComm_TxPointerLen(), 100)
        self.assertEqual(bytes(self.lib.HostComm_TxPointerByte(i) for i in range(100)), first)

        self.lib.HostComm_SetTxState(0)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 2)
        self.assertEqual(self.last_tx(), second)

        self.lib.HostComm_SetTxState(1)
        self.assertEqual(self.lib.HostComm_TryTelemetry(b"C" * 100, 100), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 2)
        self.assertEqual(self.last_tx(), second)
        self.lib.HostComm_SetTxState(0)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 3)
        self.assertEqual(self.last_tx(), b"C" * 100)

    def test_class_busy_then_recovery(self) -> None:
        record = b"R" * 100
        self.assertEqual(self.lib.HostComm_TryTelemetry(record, 100), 1)
        self.lib.HostComm_SetClassBusy(1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 0)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 0)
        self.lib.HostComm_SetClassBusy(0)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.assertEqual(self.last_tx(), record)

    def test_disconnect_reconnect_and_no_class(self) -> None:
        self.assertEqual(self.lib.HostComm_TryTelemetry(b"R" * 100, 100), 1)
        self.lib.HostComm_Service()
        self.complete_and_service()
        self.lib.HostComm_SetConfigured(0)
        self.lib.HostComm_OnSessionEnd()
        self.lib.HostComm_Service()
        self.assertEqual(self.stats().usb_disconnect_count, 1)
        self.assertEqual(self.lib.HostComm_TryTelemetry(b"D" * 100, 100), 0)
        self.assertEqual(self.stats().telemetry_records_dropped, 1)
        self.lib.HostComm_WriteCli(b"CMD\n", 4)
        self.lib.HostComm_SetConfigured(1)
        self.lib.HostComm_Service()
        self.assertEqual(self.last_tx(), b"CMD\n")

        self.lib.HostComm_Reset()
        self.lib.HostComm_SetClass(0)
        self.assertEqual(self.lib.HostComm_TryTelemetry(b"N" * 100, 100), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 0)
        self.lib.HostComm_SetClass(1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.assertEqual(self.last_tx(), b"N" * 100)

    def test_suspend_preserves_data(self) -> None:
        record = b"S" * 100
        self.assertEqual(self.lib.HostComm_TryTelemetry(record, 100), 1)
        self.lib.HostComm_SetConfigured(0)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 0)
        self.assertEqual(self.stats().usb_disconnect_count, 0)
        self.lib.HostComm_SetConfigured(1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.assertEqual(self.last_tx(), record)

    def test_rapid_reconnect_epoch_guard(self) -> None:
        first = b"A" * 100
        second = b"B" * 100
        self.assertEqual(self.lib.HostComm_TryTelemetry(first, 100), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 1)
        self.assertEqual(self.last_tx(), first)

        # Two complete sessions occur between owner-task wakeups; no completion
        # notification for the first transfer is delivered.
        self.lib.HostComm_SetConfigured(0)
        self.lib.HostComm_OnSessionEnd()
        self.lib.HostComm_SetConfigured(1)
        self.lib.HostComm_OnSessionEnd()
        self.lib.HostComm_Service()
        self.assertEqual(self.stats().usb_disconnect_count, 2)
        self.assertEqual(self.lib.HostComm_TxCount(), 1)

        self.assertEqual(self.lib.HostComm_TryTelemetry(second, 100), 1)
        self.lib.HostComm_Service()
        self.assertEqual(self.lib.HostComm_TxCount(), 2)
        self.assertEqual(self.last_tx(), second)

    def test_cdc_pending_out_retained_and_zero_length(self) -> None:
        packet = bytes(range(64))
        before = self.lib.HostComm_RearmCount()
        self.lib.HostComm_CliSetSpace(0)
        self.lib.HostComm_FillUserRx(packet, len(packet))
        self.assertEqual(self.lib.HostComm_CdcReceiveUserRx(len(packet)), 0)
        self.assertEqual(self.lib.HostComm_RearmCount(), before)
        self.assertEqual(self.lib.HostComm_CliLen(), 0)

        self.lib.HostComm_CdcNotifySpace()
        self.assertTrue(self.lib.HostComm_NotifyBits() & 2)
        self.lib.HostComm_Wait(0)
        self.assertFalse(self.lib.HostComm_NotifyBits() & 2)

        self.lib.HostComm_CliSetSpace(64)
        self.lib.HostComm_CdcResume()
        self.assertEqual(self.lib.HostComm_RearmCount(), before + 1)
        self.assertGreater(self.lib.HostComm_RearmInsideCritical(), 0)
        cli = ct.create_string_buffer(128)
        n = self.lib.HostComm_CliBytes(cli, len(cli))
        self.assertEqual(bytes(cli.raw[:n]), packet)
        self.lib.HostComm_CdcResume()
        self.assertEqual(self.lib.HostComm_RearmCount(), before + 1)
        self.lib.HostComm_CdcNotifySpace()
        self.assertFalse(self.lib.HostComm_NotifyBits() & 2)

        self.lib.HostComm_Wait(0)
        self.lib.HostComm_CdcReceiveUserRx(0)
        self.assertEqual(self.lib.HostComm_RearmCount(), before + 2)
        self.assertEqual(self.lib.HostComm_CliLen(), len(packet))
        self.assertEqual(self.lib.HostComm_AssertCount(), 0)

    def test_protocol_and_allocation_contract(self) -> None:
        main_c = (ROOT / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
        usb_task = (ROOT / "Core" / "Src" / "task_dbg_over_usb.c").read_text(encoding="utf-8")
        usb_header = (ROOT / "USB_Device" / "App" / "usbd_cdc_if.h").read_text(encoding="utf-8")
        cli_header = (ROOT / "Core" / "Inc" / "embedded_cli.h").read_text(encoding="utf-8")
        freertos = (ROOT / "Core" / "Src" / "app_freertos.c").read_text(encoding="utf-8")
        usb_cli = (ROOT / "Core" / "Src" / "usb_cli.c").read_text(encoding="utf-8")

        self.assertIn("uint32_t telemetryTaskBuffer[ 672 ]", main_c)
        self.assertNotIn("usbCDCTxTaskBuffer", main_c)
        self.assertIn("0, 1536, myTask05Buffer", main_c)
        self.assertIn("0, 256, myTask06Buffer", main_c)
        self.assertIn("sizeof(telemetryTaskBuffer)/sizeof(telemetryTaskBuffer[0])", main_c)
        self.assertIn("DbgUsb_Service()", main_c)
        self.assertIn("DbgUsb_Wait(next_wake_tick - tick)", main_c)
        self.assertIn("next_wake_tick += (skipped + 1u) * period_ticks", main_c)

        self.assertIn("#define DBG_TX_CLI_BUF_SIZE 512U", usb_task)
        self.assertIn("#define DBG_TX_TELEMETRY_BUF_SIZE 1536U", usb_task)
        self.assertIn("#define DBG_TX_CHUNK_SIZE 512U", usb_task)
        self.assertIn("#define APP_RX_DATA_SIZE CDC_DATA_FS_MAX_PACKET_SIZE", usb_header)
        self.assertNotIn("APP_TX_DATA_SIZE", usb_header)
        self.assertIn("#define EMBEDDED_CLI_HISTORY_LEN 0", cli_header)
        self.assertNotIn("usbCDCTxTaskControlBlock", freertos)
        self.assertIn('"telemetry_usb"', usb_cli)
        self.assertNotIn("usbCDCTxTaskHandle", usb_cli)

        record = main_c.split('ScapText_Begin(&record,msg,sizeof(msg),"T4");',1)[1].split('ScapText_End(&record)',1)[0]
        conversions = re.findall(r'ScapText_(U32|I32)\(', record)
        t2_extension = json.loads((ROOT / "simulation" / "scv2_sim" / "t2_fields.json").read_text())
        self.assertEqual(len(conversions), 69 + len(t2_extension) - 10)
        self.assertEqual(len(t2_extension), 24)

        d1 = ct.create_string_buffer(512)
        d1_len = self.lib.HostD1_Format(d1, len(d1))
        d1_text = bytes(d1.raw[:d1_len]).decode("ascii")
        self.assertTrue(d1_text.startswith("D2,"))
        self.assertTrue(d1_text.endswith("\r\n"))
        self.assertEqual(len(d1_text.rstrip("\r\n").split(",")), 1 + 4)

    def test_scheduler_deadline_model(self) -> None:
        """Model the exact signed-wrap/next-wake arithmetic in main.c.

        This does not execute StartTelemetryTask or the HAL; it protects the
        inferred invariant (no catch-up burst, future deadline after a skip,
        and 32-bit wrap) while the hardware path remains a static-review item.
        """
        period = 10

        def signed32(value: int) -> int:
            return ((value + 0x80000000) & 0xFFFFFFFF) - 0x80000000

        def step(next_wake: int, now: int, work: int = 0):
            if signed32(now - next_wake) < 0:
                return next_wake, False, 0
            later = (now + work) & 0xFFFFFFFF
            elapsed = (later - next_wake) & 0xFFFFFFFF
            skipped = elapsed // period
            return (next_wake + (skipped + 1) * period) & 0xFFFFFFFF, True, skipped

        next_wake, ran, _ = step(100, 95)
        self.assertFalse(ran)
        self.assertEqual(next_wake, 100)
        next_wake, ran, skipped = step(100, 125)
        self.assertTrue(ran)
        self.assertEqual(skipped, 2)
        self.assertEqual(next_wake, 130)
        self.assertGreater(signed32(next_wake - 125), 0)
        next_wake, ran, skipped = step(0xFFFFFFF0, 5)
        self.assertTrue(ran)
        self.assertEqual(skipped, 2)
        self.assertEqual(next_wake, 0x0000000E)
        self.assertGreater(signed32(next_wake - 5), 0)


if __name__ == "__main__":
    unittest.main()
