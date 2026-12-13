#!/usr/bin/env python3
"""Unit tests for lv_flash.py using an in-memory mock serial port."""
from __future__ import annotations

import sys
import types
import unittest
from pathlib import Path
from unittest import mock

# Allow importing lv_flash without pyserial installed.
if "serial" not in sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        fake_serial = types.ModuleType("serial")
        fake_serial.Serial = object  # type: ignore[attr-defined]
        sys.modules["serial"] = fake_serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lv_flash  # noqa: E402


def make_valid_image(size: int) -> bytes:
    """Create a synthetic AT32F403A firmware image with valid stack + reset vector."""
    assert size >= 1024
    stack = (0x20018000).to_bytes(4, "little")
    entry = (lv_flash.FLASH_START + 0x101).to_bytes(4, "little")  # Thumb bit set
    body = bytes((i * 37 + 13) & 0xFF for i in range(size - 8))
    return stack + entry + body


class MockSerialPort:
    """In-memory mock serial port implementing the subset of pyserial used by lv_flash."""

    def __init__(self, identity: bytes = b"\x02\x01\x02\xff\x00", ack_seq: list[bytes] | None = None):
        self.identity = identity
        self.ack_seq = list(ack_seq) if ack_seq is not None else None
        self.writes: list[bytes] = []
        self.flushes = 0
        self.reset_inputs = 0
        self._rx = bytearray()
        self._block_idx = 0

    def reset_input_buffer(self) -> None:
        self.reset_inputs += 1
        self._rx.clear()

    def flush(self) -> None:
        self.flushes += 1

    def write(self, data: bytes) -> int:
        raw = bytes(data)
        self.writes.append(raw)
        # Identity register read sequence: 0x10 0xf0 .. 0x10 0xf4
        if raw == b"".join(bytes([0x10, reg]) for reg in lv_flash.REG_NAMES):
            self._rx.extend(self.identity)
        # Block write ending in 0x0d (indicate)
        elif raw.startswith(b"\x28\xe4") and raw.endswith(b"\x0d"):
            if self.ack_seq is not None:
                if self._block_idx < len(self.ack_seq):
                    self._rx.extend(self.ack_seq[self._block_idx])
            else:
                self._rx.extend(b"\x32")
            self._block_idx += 1
        return len(raw)

    def read(self, n: int) -> bytes:
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out


class TestLvFlash(unittest.TestCase):
    def test_pad_image_to_2048_sector_with_0xff(self) -> None:
        raw = make_valid_image(2049)
        padded = lv_flash.pad_image(raw)
        self.assertEqual(len(padded), 4096)
        self.assertEqual(len(padded) % lv_flash.SECTOR_SIZE, 0)
        self.assertEqual(len(padded) % lv_flash.BLOCK, 0)
        self.assertEqual(padded[: len(raw)], raw)
        self.assertEqual(padded[len(raw) :], b"\xFF" * (4096 - 2049))

        aligned = make_valid_image(4096)
        self.assertEqual(lv_flash.pad_image(aligned), aligned)

    def test_check_image_validation(self) -> None:
        lv_flash.check_image(make_valid_image(2048))
        with self.assertRaises(ValueError):
            lv_flash.check_image(b"\x00" * 512)  # too small
        bad_stack = (0x08000000).to_bytes(4, "little") + (lv_flash.FLASH_START + 1).to_bytes(4, "little") + b"\x00" * 2040
        with self.assertRaises(ValueError):
            lv_flash.check_image(bad_stack)
        bad_entry = (0x20018000).to_bytes(4, "little") + (lv_flash.FLASH_START + 0x100).to_bytes(4, "little") + b"\x00" * 2040
        with self.assertRaises(ValueError):
            lv_flash.check_image(bad_entry)

    def test_flash_protocol_framing_padding_resync_ack_and_reboot(self) -> None:
        raw = make_valid_image(2500)  # not sector aligned -> pads to 4096 (32 blocks of 128)
        expected_padded = lv_flash.pad_image(raw)
        self.assertEqual(len(expected_padded), 4096)
        port = MockSerialPort()

        with mock.patch("lv_flash.time.sleep") as mock_sleep:
            lv_flash.flash(port, raw, dry_run=False)

        # Writes layout:
        # 0: 8-byte identity reset NOPs
        # 1: 5 register reads (0x10 0xf0..0xf4)
        # 2: 64-byte resync NOPs
        # 3: 0x22 0xe0 <FLASH_START LE>
        # 4..35: 32 blocks of 128 bytes: 0x28 0xe4 0x80 <128 bytes> 0x0d
        # 36: reboot 0x20 0xef 0x5e
        self.assertEqual(port.writes[2], b"\x00" * 64)
        self.assertEqual(port.writes[3], b"\x22\xe0" + lv_flash.FLASH_START.to_bytes(4, "little"))

        block_writes = port.writes[4:-1]
        self.assertEqual(len(block_writes), 4096 // 128)
        reconstructed = bytearray()
        for blk in block_writes:
            self.assertEqual(len(blk), 3 + 128 + 1)
            self.assertEqual(blk[:3], b"\x28\xe4\x80")
            self.assertEqual(blk[-1:], b"\x0d")
            reconstructed.extend(blk[3:-1])
        self.assertEqual(bytes(reconstructed), expected_padded)
        self.assertEqual(reconstructed[len(raw) :], b"\xFF" * (4096 - len(raw)))

        # Flush + 50 ms settle before reboot
        self.assertGreaterEqual(port.flushes, 1)
        mock_sleep.assert_called_once_with(0.05)
        self.assertEqual(port.writes[-1], b"\x20\xef\x5e")

    def test_flash_rejects_bad_ack_and_aborts_before_reboot(self) -> None:
        raw = make_valid_image(2048)
        # First block returns 0x32, second block returns wrong byte 0x00
        port = MockSerialPort(ack_seq=[b"\x32", b"\x00"])
        with self.assertRaises(RuntimeError) as ctx:
            lv_flash.flash(port, raw, dry_run=False)
        self.assertIn("0x00", str(ctx.exception))
        self.assertIn("0x32", str(ctx.exception))
        self.assertNotIn(b"\x20\xef\x5e", port.writes)

    def test_flash_rejects_timeout_and_aborts_before_reboot(self) -> None:
        raw = make_valid_image(2048)
        # First block returns 0x32, second block times out (no reply)
        port = MockSerialPort(ack_seq=[b"\x32", b""])
        with self.assertRaises(TimeoutError):
            lv_flash.flash(port, raw, dry_run=False)
        self.assertNotIn(b"\x20\xef\x5e", port.writes)

    def test_flash_dry_run_sends_no_flash_commands(self) -> None:
        raw = make_valid_image(2500)
        port = MockSerialPort()
        lv_flash.flash(port, raw, dry_run=True)
        # Only the two identity reads should have been written
        self.assertEqual(len(port.writes), 2)
        self.assertNotIn(b"\x00" * 64, port.writes)
        self.assertNotIn(b"\x20\xef\x5e", port.writes)

    def test_flash_rejects_running_firmware(self) -> None:
        raw = make_valid_image(2048)
        # 0xF3 != 0xFF means running firmware, not bootloader
        port = MockSerialPort(identity=b"\x02\x01\x02\x01\x04")
        with self.assertRaises(RuntimeError):
            lv_flash.flash(port, raw, dry_run=False)
        self.assertEqual(len(port.writes), 2)


if __name__ == "__main__":
    unittest.main()
