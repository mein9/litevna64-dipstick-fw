# DipStick for the LiteVNA 64 (experimental)

DipStick as its own firmware for Zeenko's **LiteVNA 64** (4" touch screen,
50 kHz to 6.3 GHz). The screens and the analyzer are the same source files the
NanoVNA-H4 build uses (`vna_modules/dt_*.c`). The panel is 480 x 320, the H4's
own size, so they are drawn one to one in the H4's fonts.

The LiteVNA ships with closed firmware. This port stands on
[AetherVNA](https://github.com/aethersdr/AetherVNA), the AetherSDR project's
clean-room open firmware for the LiteVNA 64: its start-up code, USB, signal
sources, sampling and screen driver are used here unchanged (`aether/`), and
DipStick takes the place of AetherVNA's own screens. See
[issue #25](https://github.com/HamRadioDude/NanoVNA-DipStick/issues/25).

**Status: V0.1 has run on one real unit** (2026-12-12: a LiteVNA 64 labelled
HW version 64-0.3.1, whose USB identity reports hardware revision 2, coming
from stock firmware v1.4.10).
It was flashed through Zeenko's bootloader with `lv_flash.py`, started, showed
the DipStick menu, and its owner went through the checks under *What to test
first* and reported that it works. No measurements were compared against
another instrument. Expect rough edges, and please report what you see, with
the hardware version printed on the back of your unit.

**Going back to the stock firmware failed on the one unit tried with the original
flasher.** That unit is labelled HW version 64-0.3.1. Stock v1.4.10
(`liteVNA64-260713.bin`) was written through the bootloader with the earlier
`lv_flash.py`, and the screen stayed blank with nothing on USB (the bootloader
still worked and DipStick went back on). Forensics identified protocol mismatches
in the original `lv_flash.py` (unpadded trailing flash sector, 1200-byte blocks
instead of 128-byte blocks, missing 64-byte NOP resync, unchecked ACK byte, and
reboot without flushing/settling). Those are now fixed and unit-tested in
`lv_flash.py` / `test_lv_flash.py`, **but the patched flasher and firmware have
not yet been bench-verified on live hardware** — do not consider return-to-stock
100% solved until confirmed on a real unit. See *Going back to the stock
firmware* and [`FORENSICS.md`](FORENSICS.md).

**Windows 11 USB console:** the earlier build failed to open on Windows 11
("A device attached to the system is not functioning") due to USB polling
starvation during settling delays, single-event polling, an EP0 `CTR_TX`/`CTR_RX`
race, and stalled `CLEAR_FEATURE(ENDPOINT_HALT)` / `GET_STATUS` requests.
Patched in `aether/main.c`, `aether/usb.c`, and `dipstick.c` (awaiting live
Windows 11 hardware verification).

**Check your hardware first.** AetherVNA mapped the board on one unit:
hardware revision 2 (AT32F403A processor, MS5351M and two MAX2871 signal
sources, 24 MHz reference, 480 x 320 screen). Its notes say the wiring was
not checked against any other revision or any other LiteVNA model (62, 67).
This port drives exactly the same pins, so the same limit applies.

## What works differently from the H4

- **The jog has two directions only.** Pressing it in cannot be read on this
  board (AetherVNA's notes). So, as in AetherVNA's own menus: a click left or
  right moves, **holding right for half a second selects**, **holding left
  goes back**. Holding does not repeat. Everything is also on the touch screen.
- **Touch works from the first start** with the touch map AetherVNA measured
  on its unit. If taps land off, run Settings > Touch calibration.
- **Which way up:** the first start puts the top of the picture at what is
  the left edge of the stock firmware's screen. If that is wrong for how you
  hold it, Settings > Screen turns it round.
- **Full 50 kHz to 6.3 GHz range** (64-bit `freq_t`), with Wi-Fi / SHF band
  presets (**WiFi 2.4G**, **WiFi 5G**, **5.8G ISM** under Band > WiFi / SHF)
  and five calibration ranges: HF (1.5–32 MHz), VHF/UHF (45–500 MHz),
  LoRa/33cm/23cm (800–1350 MHz), WiFi 2.4G (1–3 GHz), and WiFi 5G (3–6.3 GHz),
  plus "this band only" (slot 5) for dense 201-point single-band calibration.
- **No starter calibrations.** Calibrate a range before trusting a reading.
- **Sweeps are slower than on the H4**: one-port S11 measurements now use a
  2-segment capture (Reference + Port 1 only, skipping unused Port 2 — 33%
  faster at ~7.5 ms capture per point plus synthesizer settle), so a 201-point
  sweep takes roughly 2.5 to 3.5 seconds. Tune Mode (one frequency) updates
  many times a second.
- Not there yet: SD card backup, brightness setting.

## Install

The file goes in through Zeenko's own bootloader, exactly like a stock
firmware update, and lands in the same place (0x08004000). The bootloader
itself is never written. Putting the stock firmware back the same way did
not work on the test unit: read *Going back to the stock firmware* first.

1. **Get the stock firmware file for your unit first** and keep it.
2. Put the unit in its bootloader: switch it on with the jog pressed in (the
   screen stays blank), or from a running DipStick use Settings > Firmware
   update, or the `bootloader` console command.
3. Send `LiteVNA64_DipStick-V0.1.bin` (on the
   [Releases page](https://github.com/eriksalo/LiteVNA64-DipStick/releases), or build it, below). `lv_flash.py` here does it from
   Windows, Linux or macOS (Python 3 with pyserial); it sends the same bytes
   as the open NanoVNA V2 project's `bootload_firmware.py`, checks that the
   file is built for the right address, and writes only to a unit that is in
   its bootloader:
   ```
   python LITEVNA64/lv_flash.py info  --port COM12
   python LITEVNA64/lv_flash.py flash --port COM12 --file LiteVNA64_DipStick-V0.1.bin --dry-run
   python LITEVNA64/lv_flash.py flash --port COM12 --file LiteVNA64_DipStick-V0.1.bin
   ```
   Any other tool that speaks the NanoVNA V2 update protocol should do as well.
4. The unit restarts by itself into DipStick.

The stock file is `liteVNA64-260713.bin` (v1.4.10 at the time of writing), in
the "Latest firmware and software" folder linked from
[Zeenko's LiteVNA page](https://www.zeenko.tech/litevna).

**Keep your hands off the jog while the unit restarts**, other than in step 2.
AetherVNA's notes record that a restart with the jog held to one side started
the processor's built-in ROM loader ("AT32 Bootloader DFU") instead. Nothing
is lost if that happens (switch off, unplug USB, switch on), but never send
anything to that loader: it can erase Zeenko's bootloader.

### Going back to the stock firmware

**This failed on the test unit with the earlier `lv_flash.py`, and the patched
flasher still awaits live hardware bench verification.** What was done
(2026-12-12, unit labelled HW version 64-0.3.1):

1. Stock v1.4.10 (`liteVNA64-260713.bin`) sent through the bootloader with the
   original `lv_flash.py`: blank screen, nothing on USB.
2. DipStick's saved data cleared (0x08050000 to 0x0807FFFF, with the eraser
   file below), the stock file sent again, and the unit switched off with USB
   unplugged: still blank.
3. DipStick V0.1 sent again: it started as before.

What was subsequently found and patched in `lv_flash.py` (see
[`FORENSICS.md`](FORENSICS.md) for details): `lv_flash.py` now matches DiSlord's
`NanoVNA-App` bootloader protocol — padding images with `0xFF` to a 2048-byte
AT32F403A flash sector boundary, sending a 64-byte `0x00` resync preamble,
writing 128-byte blocks (`0x28 0xe4 0x80 <128 bytes> 0x0d`), strictly checking
each `0x32` ACK byte, and flushing with a 50 ms settle before rebooting. Until
this patched flow is confirmed on real hardware, treat return-to-stock as
unverified and keep a copy of Zeenko's own upload tool / `NanoVNA-App` handy.

What has already been ruled out on that unit: the chip is set to 224 KB of RAM,
which the stock file needs (option byte EOPB0 reads 0xFE); the bootloader starts
an image whose stack is at the top of that RAM; the bootloader is intact. If you
have gone back to stock from DipStick or AetherVNA, on any hardware version,
please say so in an issue.

Two helper files build from this directory. Neither is a DipStick:
`sh compile.sh eraser` makes a file that only clears DipStick's saved data
and says so on the screen; `sh compile.sh info` makes one that writes nothing
and shows the option bytes and facts about the bootloader, with a read-only
`dump` console command.

DipStick keeps its data at 0x08050000 to 0x0805CFFF, inside the area AetherVNA
uses for the same purpose. Where the stock firmware keeps its own settings
is outside that area and DipStick never writes there.

### If something goes wrong

- **Blank screen about ten seconds after plugging into a computer:** the
  computer saw the unit but did not set up its serial port, and AetherVNA's
  start-up code handed over to the bootloader (it does this so that a broken
  firmware can always be replaced). Switch off and on.
- **It keeps restarting:** after two watchdog restarts in a row the same code
  goes to the bootloader by itself. Send a firmware file.
- **A message instead of the menu** ("No reference clock"): the USB console
  still answers; `bootloader` gets you back.

## USB console

A serial port (it reports itself as AetherVNA's, since that code is unchanged).
`help` lists the commands: `version`, `capture` (the screen as text, in the
format AetherVNA's `host/screenshot.py` turns into a PNG), `erase`,
`bootloader`, `reset`. AetherVNA's measurement commands are not here: for
those, run AetherVNA itself.

## Building

Needs only `arm-none-eabi-gcc`.

```
sh LITEVNA64/compile.sh        # or: make -C LITEVNA64
```

gives `LITEVNA64/build/LiteVNA64_DipStick-V0.1.bin` (about 128 KB; 74 KB of
the 96 KB of RAM). If the compiler is not on the PATH, set `CROSS` to its
prefix, for example `CROSS=~/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-`.

## How it is put together

| File | What it is |
|---|---|
| `aether/` | AetherVNA's hardware layer from commit `552a04f` (GPL-3.0-or-later, see `aether/LICENSE`), with targeted fixes for MAX2871 SPI/PLL lock, 2-segment S11 capture, and Windows 11 USB CDC-ACM (see `FORENSICS.md`) |
| `board.c`, `board.h` | The only code that touches AetherVNA's: one raw S11 reading at a frequency, the screen turned upright, jog, touch, battery, flash. It also supplies the two functions AetherVNA's main loop calls for its own screens, which is how DipStick gets to run |
| `dipstick.c` | The NanoVNA-D names DipStick is written against (sweep with staging buffer and safe fallback, one-port calibration, storage, input), after `NANOVNA_F_V2/dipstick.c` |
| `console.c` | The USB console |
| `lv_flash.py`, `test_lv_flash.py` | Sends a firmware file through Zeenko's bootloader (128-byte blocks, 2048-byte `0xFF` sector padding, strict `0x32` ACK verification) and its mock-serial unit tests |
| `FORENSICS.md` | Root-cause analysis and summary of the LiteVNA 64 port fixes |
| `dt_port_arrow.h` | The calibration wizard's "PORT 1" heading |

AetherVNA's own calibration, screens, SD card and console are left out; the
linker drops what `vna.c` then no longer needs.

Shared code changed for this port (all guarded under `DT_LITEVNA` / `DT_BAND_COUNT > 26`,
leaving H4 and V2 builds unchanged): 64-bit `dt_freq_t` and exact integer MHz
formatting in `vna_modules/dt_screens.{h,c}`, 64-bit dip/crossing math plus Wi-Fi / SHF
band presets and `dt_cal_repair()` in `vna_modules/dt_analyzer.c`, and Wi-Fi / SHF
band group, 5 SHF calibration ranges, GHz Tune Mode steps, 64-bit keypad parsing,
and the About screen version line in `vna_modules/dt_ui.c`.

## What to test first

1. It starts and shows the main menu the right way up, colours right (yellow
   on black), text not mirrored.
2. Touch lands where you tap; the jog moves, holds select and go back.
3. Calibrate HF (OPEN, SHORT, LOAD), then Antenna Check on a known antenna or
   a 50 ohm load (SWR close to 1.0) and an open port (SWR off the scale).
4. The same on VHF/UHF, where the second pair of signal sources takes over
   at 100 MHz.
5. Settings survive a restart.

## Licence and credits

GPL v3 or later. DipStick by HamRadioDude, on NanoVNA-D by DiSlord, from the
original NanoVNA by edy555. The hardware layer is AetherVNA, Copyright (C)
2026 the AetherSDR project. Not affiliated with Zeenko.
