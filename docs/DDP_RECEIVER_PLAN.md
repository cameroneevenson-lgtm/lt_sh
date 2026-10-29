# DDP receiver: the PC's show at 100+ fps (plan, 2026-10-28)

## Why

The PC tray (`prph_strk/wled_show.py`) streams the show to the desk unit over DDP (UDP 4048). WLED 16.0.1
displays at most about 62 fps of that stream, whatever the PC sends. Measured 2026-10-28 with
`fps_test.py`: 50 fps sent shows 50; 100 shows about 62; 150 shows about 62. WLED's own effects run at
110+ fps, so the cap is WLED's network loop, not the LEDs.

lt_sh already refreshes 288 LEDs in 4.2 ms (G1b, measured), so the wire allows about 200 fps. Cameron
(2026-10-28): "Let's do that then, and see how fast we can push it."

This changes an earlier decision: the desk unit now runs lt_sh day to day as a DDP receiver in place of
WLED. The 4 MB backup in `prph_strk/_runtime/wled_backup/` stays the way back to WLED.

## What

**New `main/ddp.cpp` + `ddp.h`: a DDP receiver task.**

- **Socket:** a UDP socket bound to port 4048, served by a FreeRTOS task on core 1. Core 0 keeps Ethernet and
  HTTP; the show and analysis task are not used in receiver mode.
- **Packet format** (as `prph_strk/wled_output.packets` builds it): a 10-byte header, then RGB bytes.
  - Byte 0 holds the flags: version bits 0x40, push 0x01.
  - Byte 1 is a sequence number; bytes 2-3 are type and id.
  - Bytes 4-7 are a 32-bit big-endian byte offset; bytes 8-9 are a 16-bit big-endian length.
  - Also accept the 14-byte header that adds the timecode flag, 0x10.
- **Handling:**
  - Copy each packet's data into a back buffer at that offset, bounds-checked against 3 x LED count.
  - On a packet with the push flag set, or a full frame received, hand the back buffer to the LED task and
    refresh.
  - Data comes in GRB/RGB as the PC sends it. Match WLED: the PC sends RGB, and the strip's colour order is
    applied in the LED encoder.
- **Refresh:** reuse `leds.cpp`. The two RMT channels transmit in parallel, so one refresh is about 4.3 ms.
  - Never block the receive loop on a refresh: double-buffer.
  - If a new frame completes while a refresh is in flight, the newest wins and the older one counts as
    dropped.
- **No gamma and no brightness on the device:** the PC applies its own gamma, limiter, brightness and dither
  (WLED ran with realtime gamma off).
- **A current guard on the device as backstop:** the per-frame estimated mA at the same 2400 mA limit WLED
  had. Scale the frame down when over, and count how often it fires.
- **Timeout:** no packet for 2.5 s means black, which is WLED's realtime timeout. A strip that loses its PC
  goes dark, never full brightness.
- **Mode:**
  - DDP receiver mode is the default for the desk build: a `sdkconfig` option or build variant `ddp`, no
    show task.
  - The mic, `/capture` and the benchmarks can stay compiled but idle.
  - `/status` reports `ddp`: packets/s, frames/s received, frames/s displayed, dropped, short or bad
    packets, last sequence gap, refresh µs, the current guard's hits, and the source IP.

## Measure

1. Build the `ddp` variant locally (`tools/build.py --ddp`) and confirm it fits the OTA slot.
2. **Cameron's OK, then flash over USB-C (COM4).**
3. Run the fps test from the PC, sending 60, 100, 150 and 200, and read `/status` `ddp.displayed_fps`. The
   test script must read lt_sh's `/status` instead of WLED's `/json/info`.
4. Report the highest rate shown with no drops.

## Then the PC side (prph_strk)

- **`[wled] fps`** (default 50): the tray's draw rate.
  - Analysis stays at 50 Hz. Draws in between come from `prph_strk/interpolator.py`, already built for the
    ESP32 profile.
  - Or the whole show runs at the draw rate if the CPU allows it: about 4 ms a frame at 50, so 40% of a
    core at 100. The PC side gets its own small design when the device number is known.

## Safety and way back

- **Back to WLED:** write `_runtime/wled_backup/flash_full_2026-10-26.bin` over USB, then
  `WLED_16.0.1_ESP32_Ethernet.bin` over `/update`.
- **lt_sh `/ota`** keeps working for updates over the cable. Its rollback protects against a build that does
  not mark itself valid.
- The DDP receiver accepts frames only from the local network; there is no other control surface.

## Review fixes (Fable, 2026-10-28): binding, they override the sections above

1. **Colour order:** the PC sends RGB, and `leds::show` takes wire order (GRB) with no reorder stage. The DDP
   copy loop swaps as it copies: `grb[3i] = d[3i+1]; grb[3i+1] = d[3i]; grb[3i+2] = d[3i+2]`. No reversal.
2. **Packet filters, as WLED applies them:**
   - Header: 10 bytes, 14 with TIME 0x10. Big-endian offset and length; PUSH 0x01; VER1 0x40.
   - Drop QUERY 0x02 and REPLY 0x04. Drop STORAGE 0x08 without PUSH. Drop destinations 246, 250 and 251.
   - Treat types 0x00, 0x01 and 0x0B as RGB; reject RGBW, where `(type & 0x38) >> 3 == 3`.
   - Reject a short packet whole.
   - The sequence number is 4 bits, wrapping 15 -> 1: count gaps.
   - For 288 LEDs the PC sends one 874-byte packet per frame with PUSH set. 576 LEDs would be two packets,
     with PUSH on the second only.
3. **Three buffers:** one transmitting (the RMT encoder reads it from the ISR for 4.2 ms), one ready and one
   filling. The newest ready frame replaces the old one, and the replaced frame counts as dropped.
   - Two tasks on core 1: the socket task, and an LED task that calls `leds::init()`, then `show(black)`
     straight away, then `ota::mark_valid_once()` after its first show. After that it is notification-driven
     `show` on the ready buffer.
   - Never show a partial frame: only a complete PUSH.
4. **Socket task:**
   - `SO_RCVTIMEO` 250 ms. After each blocking recv, drain with `MSG_DONTWAIT` and keep the last push.
   - Call `esp_task_wdt_reset()` each loop, and run the 2.5 s timeout-to-black from the same loop.
   - Black on timeout is our choice; WLED goes back to its own effect instead.
   - `sdkconfig.defaults`: `CONFIG_LWIP_TCPIP_TASK_AFFINITY_CPU0=y`.
5. **Current guard:** per output, 1200 mA each, as the unit had per bus. Use WLED's formula:
   `mA = sum(r+g+b) * 55 / 765 + 1 per LED`, and when over, scale by `limit*255/total + 1` (/256).
   - It is an immediate clamp with no recovery filter, counted per output.
   - Don't reuse `Settings.max_ma` (2200).
6. **Plumbing:**
   - `main/Kconfig.projbuild`: `PRPH_DDP`.
   - `main/CMakeLists.txt`: `ddp.cpp`, the `PRPH_DDP` define, `lwip` in REQUIRES.
   - New `sdkconfig.ddp`: `CONFIG_PRPH_DDP=y`, `CONFIG_PRPH_SPIKE=n`.
   - `app_main`: `#if CONFIG_PRPH_DDP` calls `ddp::start()` in place of `show::start()`.
   - `status.cpp`: `ddp::status_json`, with `displayed_fps` as a 1 s rolling rate.
   - `http.cpp`: the root text mentions DDP 4048.
   - `tools/build.py`: a `--ddp` flag, `VARIANTS["ddp"]`, suffix `_ddp`.
   - README: the variant, the `/status` ddp fields, and the reference branch, which lives on origin as
     `wled-reference` (`git fetch origin wled-reference`).
7. **The way back is only** the full 4 MB `write_flash 0x0` over USB, then WLED 16.0.1 over `/update`.
   **`/ota?force=1` with a WLED image is NOT a way back:** the partition tables differ. The backup is
   0.15.3. Today's v16 settings are saved as `prph_strk/_runtime/wled_backup/{cfg,presets,state}_v16_2026-10-28.json`
   to restore after.
8. **Test script:** `prph_strk/tools/fps_test.py` reads lt_sh's `/status`: `ddp.displayed_fps`,
   `ddp.dropped` and `leds.refresh_us_max`.
9. **Expected:** about 200 fps clean. Past about 215 the latch gap vanishes and the strip tears; it does not
   drop frames.

## Status (2026-10-28)

- **Flashed and running on the desk unit.** `ccc2e31` was sent over `/ota`, which proves the OTA path, and the
  unit marks itself valid.
- **fps_test: displayed 62 / 102 / 152 / 202 fps for 60 / 100 / 150 / 200 sent,** with 1-7 dropped per 10 s.
  A refresh takes 4.4-4.8 ms.
- **The board powers the strip through a relay on GPIO 18,** active high: WLED's `hw.relay`. lt_sh now switches
  it on in `leds::init`. Without it the frames were sent but the strip stayed dark.

- **Superseded as the desk build by the hybrid (2026-10-28 night): see the README's "The hybrid build". Last good: `dist/lt_sh_cb8e093c15_hybrid.bin` (the real show); before it `dist/known_good/lt_sh_87a5faa833_hybrid_RUNNING_BEFORE_SHOW.bin` (the placeholder hybrid), and the ddp image `dist/known_good/lt_sh_ccc2e318c0_ddp_RUNNING_BEFORE_HYBRID.bin`.**
