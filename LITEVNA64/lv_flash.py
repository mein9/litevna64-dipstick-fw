#!/usr/bin/env python3
"""Send a firmware file to a LiteVNA 64 through Zeenko's bootloader, from Windows, Linux or macOS.

The bytes on the wire are those of the open NanoVNA V2 project's bootload_firmware.py
(github.com/nanovna-v2/NanoVNA2-firmware), which needs a Unix tty; this one does not.
The bootloader itself (0x08000000-0x08003FFF) is never written: images start at 0x08004000.

    python lv_flash.py info  --port COM12
    python lv_flash.py flash --port COM12 --file firmware.bin --dry-run
    python lv_flash.py flash --port COM12 --file firmware.bin
"""
from __future__ import annotations

import argparse
import logging
import os
import select
import sys
import time
from pathlib import Path

try:
    import serial  # type: ignore[import-not-found]
except ModuleNotFoundError:
    serial = None  # POSIX stdlib fallback below

try:
    import termios
    import tty
except ModuleNotFoundError:
    termios = None
    tty = None

log = logging.getLogger("lv_flash")

FLASH_START = 0x08004000
SETTINGS_START = 0x08050000          # DipStick and AetherVNA keep saved data from here up
SECTOR_SIZE = 2048                   # AT32F403A flash sector size
BLOCK = 128                          # bytes per acknowledged block (matches DiSlord's NanoVNA-App)
ACK_OK = b"\x32"                     # expected bootloader reply to 0x0d (indicate)
RESYNC_NOPS = b"\x00" * 64           # protocol resync before setting flash address
REG_NAMES = {0xF0: "device variant", 0xF1: "protocol version", 0xF2: "hardware revision",
             0xF3: "firmware major", 0xF4: "firmware minor"}


class _PosixSerial:
    """Minimal raw-TTY serial wrapper using Python stdlib when pyserial is unavailable."""

    def __init__(self, path: str, timeout: float = 5.0) -> None:
        self._path = path
        self._timeout = timeout
        self._fd = -1

    def __enter__(self) -> "_PosixSerial":
        if termios is None or tty is None:
            raise RuntimeError("pyserial is required on this platform (pip install pyserial)")
        fd = os.open(self._path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            os.set_blocking(fd, True)
            attrs = termios.tcgetattr(fd)
            tty.setraw(fd)
            attrs = termios.tcgetattr(fd)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 1
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd
        return self

    def __exit__(self, *_exc: object) -> None:
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1

    def reset_input_buffer(self) -> None:
        assert termios is not None
        termios.tcflush(self._fd, termios.TCIFLUSH)

    def flush(self) -> None:
        assert termios is not None
        termios.tcdrain(self._fd)

    def write(self, data: bytes) -> int:
        view = memoryview(data)
        sent = 0
        deadline = time.monotonic() + self._timeout
        while sent < len(view):
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError("serial write timed out")
            _, w, _ = select.select([], [self._fd], [], rem)
            if not w:
                raise TimeoutError("serial write timed out")
            n = os.write(self._fd, view[sent:])
            if n <= 0:
                raise OSError("serial write failed")
            sent += n
        return sent

    def read(self, size: int = 1) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + self._timeout
        while len(buf) < size:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            r, _, _ = select.select([self._fd], [], [], rem)
            if not r:
                break
            chunk = os.read(self._fd, size - len(buf))
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)


def open_port(path: str, timeout: float = 5.0):
    if serial is not None:
        return serial.Serial(path, timeout=timeout, write_timeout=timeout)
    return _PosixSerial(path, timeout=timeout)


def read_identity(port) -> dict[int, int]:
    """Read registers 0xf0-0xf4. Changes nothing on the unit."""
    port.write(bytes(8))             # reset the protocol to a known state
    port.reset_input_buffer()
    port.write(b"".join(bytes([0x10, reg]) for reg in REG_NAMES))
    reply = port.read(len(REG_NAMES))
    if len(reply) != len(REG_NAMES):
        raise TimeoutError(f"the unit answered {len(reply)} of {len(REG_NAMES)} bytes")
    return dict(zip(REG_NAMES, reply))


def in_bootloader(identity: dict[int, int]) -> bool:
    return identity[0xF3] == 0xFF    # firmware major reads 0xff only in the bootloader


def block_command(data: bytes) -> bytes:
    """One block as FIFO writes of up to 255 bytes, then an 'indicate' the bootloader answers when done."""
    parts: list[bytes] = []
    for i in range(0, len(data), 255):
        chunk = data[i:i + 255]
        parts += [b"\x28\xe4", bytes([len(chunk)]), chunk]
    parts.append(b"\x0d")
    return b"".join(parts)


def pad_image(image: bytes, sector_size: int = SECTOR_SIZE) -> bytes:
    """Pad firmware image with 0xFF to an AT32F403A flash sector boundary."""
    rem = len(image) % sector_size
    if rem == 0:
        return image
    return image + b"\xFF" * (sector_size - rem)


def check_image(image: bytes) -> None:
    """Refuse a file that does not look like a program for 0x08004000."""
    if len(image) < 1024 or len(image) > SETTINGS_START - FLASH_START:
        raise ValueError(f"{len(image)} bytes is not a plausible firmware size")
    stack = int.from_bytes(image[0:4], "little")
    entry = int.from_bytes(image[4:8], "little")
    if not 0x20000000 < stack <= 0x20038000:
        raise ValueError(f"first word 0x{stack:08x} is not a RAM address: not a firmware image for this chip")
    if not FLASH_START <= entry < FLASH_START + len(image) or not entry & 1:
        raise ValueError(f"start address 0x{entry:08x} is outside the file: not built for 0x{FLASH_START:08x}")
    log.info("image: %d bytes, stack 0x%08x, start 0x%08x", len(image), stack, entry)


def flash(port, image: bytes, dry_run: bool) -> None:
    identity = read_identity(port)
    for reg, value in identity.items():
        log.info("%-17s 0x%02x", REG_NAMES[reg], value)
    if not in_bootloader(identity):
        raise RuntimeError("the unit is running its firmware, not the bootloader: switch it on with the jog pressed in")
    padded = pad_image(image)
    if len(padded) > SETTINGS_START - FLASH_START:
        raise ValueError(f"padded image ({len(padded)} bytes) exceeds flash area before settings")
    if dry_run:
        log.info("dry run: bootloader found, %d bytes (%d padded to %d-byte sector) would be written at 0x%08x; nothing sent",
                 len(image), len(padded), SECTOR_SIZE, FLASH_START)
        return
    port.write(RESYNC_NOPS)
    port.write(b"\x22\xe0" + FLASH_START.to_bytes(4, "little"))
    for offset in range(0, len(padded), BLOCK):
        port.write(block_command(padded[offset:offset + BLOCK]))
        ack = port.read(1)
        if len(ack) != 1:
            raise TimeoutError(f"no answer after the block at offset {offset}: the image is incomplete, "
                               "leave the unit in the bootloader and send a file again")
        if ack != ACK_OK:
            raise RuntimeError(f"unexpected bootloader ACK 0x{ack[0]:02x} (expected 0x32) at offset {offset}: "
                               "the image is incomplete, leave the unit in the bootloader and send a file again")
        if (offset + BLOCK) % SECTOR_SIZE == 0 or offset + BLOCK >= len(padded):
            log.info("written %d / %d", min(offset + BLOCK, len(padded)), len(padded))
    port.flush()
    time.sleep(0.05)
    port.write(bytes([0x20, 0xEF, 0x5E]))    # restart into the new firmware
    port.flush()
    log.info("done: the unit is restarting")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=["info", "flash"])
    parser.add_argument("--port", required=True, help="serial port, e.g. COM12 or /dev/ttyACM0")
    parser.add_argument("--file", type=Path, help="firmware .bin (flash)")
    parser.add_argument("--dry-run", action="store_true", help="check the file and the unit, send nothing")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    try:
        image = b""
        if args.action == "flash":
            if args.file is None:
                parser.error("flash needs --file")
            image = args.file.read_bytes()
            check_image(image)
        with open_port(args.port, timeout=5) as port:
            if args.action == "info":
                identity = read_identity(port)
                for reg, value in identity.items():
                    log.info("%-17s 0x%02x", REG_NAMES[reg], value)
                log.info("mode: %s", "bootloader" if in_bootloader(identity) else "firmware running")
            else:
                flash(port, image, args.dry_run)
    except (OSError, ValueError, RuntimeError, TimeoutError) as error:
        log.error("error: %s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
