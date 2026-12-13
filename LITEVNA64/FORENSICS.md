# LiteVNA 64 DipStick — Forensics & Patch Summary

This document summarizes the root causes identified across four problem areas in the initial experimental LiteVNA 64 DipStick port and the surgical fixes applied in this branch.

> **Verification status:** All firmware binaries build cleanly (`-Wall -Wextra -Werror` on `aether/`), the `lv_flash.py` protocol unit test suite (`test_lv_flash.py`) passes, and the shared DipStick PC simulator (`tools/sim/dt_sim` and `dt_sim_v2`) passes with zero regressions. **Live bench verification on hardware is still required before declaring return-to-stock and Windows 11 USB fixes 100% confirmed.**

---

## 1. Return-to-Stock Bootloader Flashing (`LITEVNA64/lv_flash.py`)

### Root Causes
1. **Unpadded trailing flash sector:** Zeenko's AT32F403A bootloader erases/programs in 2048-byte sectors and buffers FIFO writes (`0x28 0xe4`). Sending an unaligned firmware image without `0xFF` padding to a 2048-byte sector boundary risks leaving the final partial sector uncommitted or corrupted when the reboot command (`0x20 0xef 0x5e`) executes.
2. **Oversized block framing (`BLOCK = 1200`):** The previous script sent 1200-byte chunks split across five 255-byte FIFO writes before a single `0x0d` indicate, whereas DiSlord's `NanoVNA-App` sends `128`-byte blocks (`0x28 0xe4 0x80 <128 bytes> 0x0d`) and waits for the `0x32` ACK per block.
3. **Missing protocol resync & unverified ACK byte:** `lv_flash.py` did not send a 64-byte `0x00` NOP resync preamble before setting the flash start address (`0x22 0xe0 <0x08004000>`), and only checked `len(port.read(1)) == 1` instead of verifying that the reply byte was actually `0x32`.
4. **Immediate reboot without flush/settle:** Sending `0x20 0xef 0x5e` immediately without flushing the serial buffer and pausing risked cutting off the final write commit.

### Fixes
- Pad firmware images with `0xFF` to a `2048`-byte AT32F403A flash sector boundary (`pad_image()`).
- Send `b"\x00" * 64` resync NOPs before `0x22 0xe0 <FLASH_START>`.
- Set `BLOCK = 128`, frame each block as `0x28 0xe4 0x80 <128 bytes> 0x0d`, and **explicitly assert `ack == b"\x32"`** (aborting before reboot with a clear error on timeout or unexpected byte).
- Flush the serial port (`port.flush()`) and wait 50 ms before issuing the reboot command (`0x20 0xef 0x5e`), then flush again.
- Added unit tests in `LITEVNA64/test_lv_flash.py` with an in-memory mock serial port covering sector padding, 64-byte NOP preamble, 128-byte block framing, `0x32` ACK checks, bad-ACK/timeout aborts, and `--dry-run`.

---

## 2. MAX2871 SPI Timing, PLL Lock & Error Retries (`aether/gpio.c`, `aether/vna.c`, `board.c`, `dt_analyzer.c`)

### Root Causes
1. **Slow GPIO slew & missing SPI hold time:** `P_SYN_CLK`, `P_SYN_DATA`, `P_LE_STIM`, and `P_LE_LO` were configured as 2 MHz outputs (`cfg = 0x2`), and `mx_write()` used only `delay_cycles(4)` (~83 ns at 48 MHz) with **zero delay** between `CLK = 0` and changing `DATA` for the next bit.
2. **Incomplete MAX2871 power-up sequence:** `mx_init()` only programmed R5..R1 once (omitting R0 and the datasheet-mandated second R5..R0 write after a 20 ms pause).
3. **Conservative PLL configuration & short settle time:** AetherVNA ran the MAX2871s at `DBR = 0` (24 MHz PFD), `CP = 7` (~2.5 mA), `CPL = 1`, `CDM = 0`, and `SETTLE_HIGH_US = 1000` (1 ms), yielding 4x lower loop gain than the PCB loop filter was designed for and insufficient margin across divider transitions.
4. **Dead `r2` guard in `measure_point()`:** `aether/vna.c:496` clamped a local `r2` variable that was never used in `c_div(z[1], r1)`, allowing divide-by-zero / `NaN` when the reference signal dropped out.
5. **Swallowed warning flags:** `board.c:lv_measure_s11()` returned `pts[0].flags` (>= 0) instead of `-1` when `PF_LOWREF`, `PF_MISSED`, or `PF_CLIP` occurred, preventing `dipstick.c` from retrying failed points.
6. **Disabled calibration spike repair:** `vna_modules/dt_analyzer.c:703` stubbed `dt_cal_repair()` for all `DT_V2` targets, even though `DT_LITEVNA` stores `Ed/Es/Er` error terms in `current_props._cal_data[0..2]` with the same layout as NanoVNA-H4 and has synthesizer band/divider transitions.

### Fixes
- Added `pin_out_fast()` (50 MHz push-pull, `cfg = 0x3`) in `aether/gpio.c` for `P_SYN_CLK`, `P_SYN_DATA`, `P_LE_STIM`, and `P_LE_LO`.
- Increased `mx_write()` setup, clock high, clock low (data hold), and `LE` pulse delays to `delay_cycles(12)` (~250 ns at 48 MHz).
- Implemented the MAX2871 datasheet power-up sequence in `mx_init()`: program R5..R0 twice separated by `delay_us(20000)`.
- Updated MAX2871 configuration for stronger lock reliability while preserving exact 12,000 Hz coherent IF math:
  - `DBR = 1` (`f_PFD = 48 MHz`), `R = 1`, `CP = 15`, `PDP = 1`
  - `BS = 960` (`0x3C0`: exact 50 kHz VAS clock at 48 MHz PFD per datasheet)
  - `CPL = 3`, `CDM = 2`, `CDIV = 6`, `MX_M = 4000` (12 kHz VCO step; `u = (vco + 6000) / 12000`, `ulo = u + (1ull << diva)` — verified exact 12,000.000 Hz IF across 50 MHz–6.3 GHz)
  - `SETTLE_HIGH_US = 2000` (2 ms).
- Guarded `c_div()` against near-zero denominators and fixed the `PF_LOWREF` check in `measure_point()` / `measure_point_s11()`.
- Updated `board.c:lv_measure_s11()` to return `-1` on `PF_LOWREF | PF_MISSED | PF_CLIP` or non-finite values so `dipstick.c` retries with a fresh retune.
- Enabled `dt_cal_repair()` for `DT_LITEVNA` in `vna_modules/dt_analyzer.c` (`#if defined(DT_V2) && !defined(DT_LITEVNA)`), leaving other `DT_V2` builds untouched.

---

## 3. Sweep Buffering, Leading-Point Fallback & 33% Faster S11 Capture (`dipstick.c`, `aether/vna.c`)

### Root Causes
1. **Torn sweep buffer:** `sweep()` wrote directly into `measured[0][i]` as each point completed; an early abort on touch or jog input left half-old / half-new data in `measured[0]`.
2. **False SWR 1.00 on leading-point failure:** `last[2]` initialized to `{0, 0}` (Γ = 0, SWR 1.00). If point 0 failed, DipStick recorded a synthetic perfect 50 Ω match.
3. **Unused Port 2 capture overhead:** DipStick only uses 1-port S11, yet `measure_point()` ran `capture3()` (Reference + Port 1 + Port 2 = 11.3 ms of tight ADC polling without USB servicing).

### Fixes
- Added `capture2()` and `measure_point_s11()` in `aether/vna.c` (Reference + Port 1 only, keeping `capture3()` and `measure_point()` intact for 2-port callers). This reduces capture time by 33% (from ~11.3 ms to ~7.5 ms) and shortens the un-polled USB window accordingly.
- Added a static staging buffer `sweep_tmp[SWEEP_POINTS_MAX][2]` in `dipstick.c` and commit to `measured[0]` via `memcpy` only when the full sweep finishes without interruption.
- Tracked `have_last` and `first_valid`: leading failed points are back-filled from `sweep_tmp[first_valid]` once a valid point arrives, or set to `{1.0f, 0.0f}` (open / SWR ∞ — never `{0, 0}`) if the entire sweep fails.

---

## 4. Windows 11 USB CDC-ACM Console (`aether/main.c`, `aether/usb.c`, `dipstick.c`)

### Root Causes
1. **USB polling starvation during delays:** `delay_us()` busy-waited up to 6–20 ms during synthesizer/band settling without calling `usb_poll()`, causing Windows 11 `usbser.sys` control transfers (`GET_LINE_CODING`, `SET_LINE_CODING`, `SET_CONTROL_LINE_STATE`) to time out.
2. **Single-event polling:** `usb_poll()` processed at most one `USB_INTSTS` event per call, falling behind when back-to-back SETUP/DATA/STATUS packets queued during ADC capture.
3. **EP0 `CTR_TX` + `CTR_RX` race:** When `EP_CTR_TX` (status/IN complete) and `EP_CTR_RX` (next SETUP or OUT) were set simultaneously, the `CTR_TX` branch called `ep_set_rx(0, RX_VALID)` before `CTR_RX` had read the pending SETUP packet from PMA.
4. **Missing standard requests:** `CLEAR_FEATURE(ENDPOINT_HALT)` (`0x02 / 0x01`) and interface/endpoint `GET_STATUS` (`0x81 / 0x00`, `0x82 / 0x00`) stalled EP0, triggering Windows error `ERROR_GEN_FAILURE` ("A device attached to the system is not functioning").

### Fixes
- Updated `delay_us()` in `aether/main.c` to feed the watchdog, advance `ms_ticks`, and call `usb_poll()` every 200 µs (with `usb_ready` and re-entrancy guards in `aether/usb.c` so `usb_init()` and `usb_restart()` remain safe).
- Added a drain loop (up to 16 iterations while `USB_INTSTS & 0xFF00`) in `usb_poll()`.
- Fixed the EP0 `CTR_TX` + `CTR_RX` race so `CTR_TX` only sends the next chunk or re-arms `RX_VALID` when `!(r & EP_CTR_RX)`, and `EP_SETUP` resets stale IN transfer state before calling `handle_setup()`.
- Implemented `CLEAR_FEATURE(ENDPOINT_HALT)` (clearing endpoint data toggle and un-stalling EP1/EP2/EP3), interface/endpoint `GET_STATUS`, and `GET_INTERFACE` cleanly without stalling EP0.
- Exposed `bool usb_ep0_busy(void)` (`lv_usb_ep0_busy()` in `board.h`) and added a short pre-capture poll window (up to 5 ms) in `dipstick.c` and `measure_point_s11()` whenever an EP0 control transfer is in flight.

## Live Bench Verification (2026-12-12, Zeenko LiteVNA 64 ZN-406, HW rev 2)

- **Bootloader backup:** Flashed `LiteVNA64_Info.bin` via patched `lv_flash.py` (128-byte blocks, 2048-byte `0xFF` sector padding, strict `0x32` ACK) and dumped the full 16 KB Zeenko bootloader (`0x08000000..0x08003FFF`).
- **Return-to-stock verified:** Entered Zeenko's bootloader via USB (`bootloader`), flashed official `liteVNA64-260713.bin` (`v1.4.10`, 86,584 B padded to 88,064 B) with patched `lv_flash.py` — every block acknowledged with `0x32`, and the unit rebooted cleanly back into stock firmware (`HW 0x02`, `FW 2.2`, normal LCD UI & USB).
- **Patched DipStick boot & USB verified:** Re-entered bootloader, flashed patched `LiteVNA64_DipStick-V0.1.bin` (128,444 B padded to 129,024 B) — booted cleanly into DipStick Main Menu, USB console responded cleanly (`version`, `help`, full 30-strip 320x480 `capture`).
