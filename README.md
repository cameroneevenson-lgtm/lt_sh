# lt_sh

Standalone ESP-IDF firmware that runs the prph_strk music light show on a WLED-class ESP32 LED
controller (Gledopto GL-C-618WL reference unit) with its own PDM microphone: no PC, no WLED.

- The show itself is `prph_core` (portable C++17), which lives in `prph_strk/prph_core` next to the
  Python reference it is checked against frame for frame, and is vendored in here by script.
- Plan, budgets, gates and the trial/revert procedure: `prph_strk/docs/ESP32_PORT_PLAN.md`.
- Branch `wled-reference` (and this branch's history before the first lt_sh commit): upstream WLED
  `main` at 20e7a71 plus all tags, reference only. It lives on origin: `git fetch origin wled-reference`.
- The desk unit runs the **`ddp` build** day to day since 2026-11-13 (`232aacc067`): only the DDP receiver for the PC
  tray's show, in place of WLED (`docs/DDP_RECEIVER_PLAN.md`; its "Review fixes" section is binding). No on-device show,
  button or mic: the PC show always uses loopback, and only the home unit listens to a mic (Cameron 2026-11-13). Before
  that it ran the `hybrid` build below (last `ef3e9f17c0`; `/ota` it to go back).
- The home unit runs the **`home` build** (below): the on-device mic show on one 180-LED strip, no PC.

Status: the `home` build runs on the home unit with the real prph_core (prph_strk `c04f880`, 2026-11-13: `Core::set_gain`
on the song-swing core).
The spike/nospike builds (the standalone show, `main/show.cpp`) were ported to the same Core API; `--no-spike`
builds and links, but has not run on the unit since.

## Layout

The IDF project is the repo root.

| Path | What |
| --- | --- |
| `CMakeLists.txt` | the project; pins ESP-IDF to exactly 5.5.6; app version = the lt_sh commit (+`-dirty`) |
| `sdkconfig.defaults` | 240 MHz, both cores, -O2, rollback on, task WDT panic, Ethernet RMII clock in on GPIO 0, RMT ISR in IRAM |
| `sdkconfig.nospike`, `sdkconfig.never_valid`, `sdkconfig.ddp` | overlays for the other build variants |
| `partitions.csv` | 4 MB: nvs, otadata, `ota_0` + `ota_1` of 0x1E0000 each, no factory slot |
| `main/` | the firmware glue: `app_main`, `settings` (every pin and the NVS settings), `net`, `mic`, `capture`, `leds`, `show` (the two tasks, seqlock), `ddp` (the DDP receiver's two tasks), `http`, `ota`, `status`, `bench` |
| `components/prph_core/` | **vendored**, never edited here: `tools/vendor_core.py` copies it from a prph_strk commit and records it in `VENDORED_FROM.txt` / `prph_vendor.h` |
| `tools/build.py` | the local build (no CI) |
| `tools/vendor_core.py` | re-vendor prph_core (`--rev`, `--check`) |
| `tools/fma_probe.py` | re-runs the fused multiply-add check |

## Build (local; nothing is flashed)

From PowerShell or cmd with the system python (`idf_tools.py` refuses Git Bash):

    C:\Users\athankachan\AppData\Local\Programs\Python\Python312\python.exe tools\build.py            # G1b spike build
    ... tools\build.py --no-spike       # without benchmarks and test pattern (build_nospike/)
    ... tools\build.py --never-valid    # the OTA rollback test build (build_never_valid/)
    ... tools\build.py --ddp            # the DDP receiver, the desk build (build_ddp/, files end _ddp)
    ... tools\build.py --clean          # from scratch

It applies `idf_tools.py export --format key-value` to its child environment (IDF at
`C:\Users\athankachan\esp\v5.5.6\esp-idf`, override with `LT_SH_IDF_PATH`), runs `idf.py build`, `merge-bin` and
`size` with the IDF venv's python, and writes to `dist/`:

- `lt_sh_<ver>_merged.bin`: bootloader + partition table + otadata + app, for `write_flash 0x0` over USB-C;
- `lt_sh_<ver>.bin`: the app alone, for `POST /ota`;

then prints the app size against the 0x1E0000 slot. A clean build takes about 6 minutes, an incremental one
under 30 s. A build dir keeps its `sdkconfig`, so a changed `sdkconfig.defaults` or overlay reaches an existing
variant only with `--clean`.

Re-vendor the core after a prph_strk change: `python tools\vendor_core.py [--rev <sha>]`, then build.
The copy here is named in `components/prph_core/VENDORED_FROM.txt` (and `/status` `fw.prph_core`).

## On the unit (Cameron only; see the plan's "Build, flash, trial, revert" for the whole trial and the revert)

    esptool --chip esp32 --port COM4 --baud 921600 write_flash 0x0 dist\lt_sh_<ver>_merged.bin
    curl http://<ip>/status
    curl --data-binary @dist\lt_sh_<ver>.bin http://<ip>/ota          # then it restarts into the other slot
    curl -o capture.raw "http://<ip>/capture?s=10"                      # 10 s of raw mic, s16le 22050 Hz mono

The console (115200 on the USB-C port) prints the IP DHCP gave (`net: IP ...`), and the `/status` JSON once
a minute. `/ota` refuses an image that is not an lt_sh build (`?force=1` overrides) and the merged image.
A new image marks itself valid after its first drawn frame (HTTP already up); one that restarts before that is
rolled back by the bootloader. The `--never-valid` build is the deliberate failure for the G1b check: sent over
`/ota` it runs 20 s, restarts without marking itself valid, and the previous build comes back.

## The DDP receiver (`--ddp`)

`CONFIG_PRPH_DDP` replaces the show with two tasks on core 1 (`main/ddp.cpp`); core 0 keeps Ethernet, lwIP and
HTTP. The mic, `/capture` and the benchmarks stay compiled but idle.

- `ddp_rx` (priority 6) owns the UDP socket on 4048 (`SO_RCVTIMEO` 250 ms, then a `MSG_DONTWAIT` drain). It
  drops what WLED drops (not version 1, QUERY, REPLY, STORAGE without PUSH, destinations 246/250/251, RGBW or
  any type other than 0x00/0x01/0x0B, a datagram shorter than its header + length), and anything from outside
  the unit's own subnet. It copies RGB into GRB wire order at the byte offset, clamped to 3 x LED count.
- A frame is shown only on a PUSH whose packets ran contiguously from offset 0; anything else counts as
  `incomplete`. Before it is handed over, each output is clamped to `CONFIG_PRPH_GUARD_MA` (4200 mA; 2700 in the home build) (WLED's estimate,
  `sum(r+g+b) * 55 / 765 + 1` mA per LED, scaled by `limit*255/total + 1` over 256, no recovery filter).
- Three buffers: one transmitting, one ready, one filling. A ready frame replaced before `ddp_led` took it is
  `dropped`. The filling buffer starts as a copy of the last published frame.
- `ddp_led` (priority 7) runs `leds::init`, shows black, marks the image valid, then shows each ready frame.
- No packet for 2.5 s: black (WLED would go back to its own effect). No gamma or brightness on the device.

`/status` `ddp`: `port`, `running`, `leds_ready`, `active`, `source` (the last sender's IP), `source_changes`,
`last_packet_ms_ago`, the rates over the last full second `packets_per_s`, `frames_per_s`, `displayed_fps`,
the counters `packets`, `frames`, `displayed`, `dropped`, `incomplete`, `short`, `bad`, `clipped`, `foreign`
(+ `foreign_source`), `seq_gaps`, `last_seq_gap` (packets missing at the last gap), `rx_errors`, `timeouts`,
`refresh_us_last`/`refresh_us_max`, `led_errors`, and `guard` (`limit_ma`, per-output `hits`, `ma_last`,
`ma_max`). `fw.ddp` is true. `prph_strk/tools/fps_test.py` streams a test pattern at chosen rates and reads these.

**The way back to WLED is only** the 4 MB backup written over USB, then WLED 16.0.1 over its `/update`:

    esptool --chip esp32 --port COM4 --baud 921600 write_flash 0x0 prph_strk\_runtime\wled_backup\flash_full_2026-10-26.bin

The backup is WLED 0.15.3; restore today's settings from
`prph_strk/_runtime/wled_backup/{cfg,presets,state}_v16_2026-10-28.json` afterwards. `/ota?force=1` with a WLED
image is **not** a way back: the partition tables differ.

`/status` carries: firmware (version, IDF, prph_core commit, reset reason), uptime, heap (now, minimum, largest
block, and at each boot stage), Ethernet, the show (µs per analysis and per draw, late frames, bpm, mood) or,
in the `ddp` build, the receiver (above),
the mic (state, measured rate over 10 s, RMS and peak over 1 s, overflows), the calibration curve
(`MIC_MEASURED`, its capture hash, a CRC-32 of the compiled tables), the LED outputs (refresh µs, errors), the
capture, OTA state, the settings with every pin, and with the spike build the benchmarks (`bench`).


## The hybrid build (`--hybrid`, `CONFIG_PRPH_HYBRID`)

The desk build from 2026-10-28 night: the `ddp` receiver unchanged (same tasks, priorities, buffers, filters, guard,
timeout) plus the on-device show behind an arbiter (`main/arbiter.*`, `button.*`, `hybrid_show.*`).

- **One LED owner.** Mode `PC` / `IDLE_DARK` / `IDLE_SHOW`. `leds::show_as(source, grb)` (and the draw task's
  `begin_as`/`end_tx`) transmit only for the current owner, under one mutex. PC = a non-black DDP frame within 2.5 s;
  the tray's black keep-alives are idle (shown in PC and IDLE_DARK, dropped in IDLE_SHOW, counted in `leds.suppressed`).
- **`idle_show`** (NVS u8) is the standing choice: while set, the show runs whenever the PC is idle, also after a power
  cut. The GPIO 17 button (pull-up, active low, 10 ms poll, 50 ms debounce) flips it on a release under 600 ms; a longer
  press is reserved (logged). Never on without a press. `draw_fps` (NVS, default 100) is the show's draw rate.
- **Show tasks** (`hy_analyse` core 0 at priority 6, above httpd; `hy_draw` core 1 at 5) are created once and parked on an event group
  outside IDLE_SHOW (no mic CPU: `mic::stop()` disables the I2S channel, `start()` re-enables it). The draw task renders
  the next frame into the second grb buffer while the first is on the wire; show time rebases at each start.
- **The show is prph::Core** (prph_strk's prph_core). `Core::init` once at boot on `hy_analyse` (its `restart()` needs
  more than the 4 KB main task); `restart()` on every IDLE_SHOW start (under the lock); per hop of 441 samples (50 Hz)
  `feed` -> `analyse` -> a 3-deep queue. Config = the core's one look (nothing but brightness 0.48 and the silence gate is configurable), wide window 512, the mic curve and `MIC_GAIN`, the silence gate on; 288 virtual pixels on 144 + 144 LEDs
  (output 1 not fitted).
- **One clock, the mic's.** Core stamps analysis j at j / 50 s (a count of hops). Each analysis's wall time minus its
  show time is an offset; their upper envelope (sinking 20 us per analysis, so it follows the mic's ppm drift: this
  unit's mic measured -36..-140 ppm over 1-minute runs, too short to settle the number) maps wall time to show time.
  `hy_draw` wakes on a 1/draw_fps grid, takes the slot k due at the wake (envelope + 2 ms + k / fps, floor),
  pushes each queued analysis up to slot k's own, then renders slot k (`push` and `render` on one task, under the lock).
  So no slot is lost to an early analysis, every frame lights one period + a refresh after it is drawn (a constant
  latency), and esp_timer and the mic never drift apart. An iteration that overruns the period (`draw_late`) waits for
  the next tick instead of the grid point it missed, so the task blocks every iteration (IDLE1 feeds the task watchdog)
  and the next frame is the slot due then (`draw_skipped` counts the ones jumped over); the absolute grid alone ran core 1
  flat out for tens of seconds after an overrun (W5, 2026-10-29). `/status` counts `draw_skipped`, `draw_held`,
  `draw_waited`, `queue_dropped`, `stalls`, and `push_lag_ms` (the envelope after the restart); `mic.run` is samples /
  esp_timer since the mic started (`ppm`).
- **RAM.** Core (116,224 B) is raw storage in `.bss`, constructed at boot; Buffers is one heap allocation at boot (3,888 B
  smaller than prph_core's default: `CMakeLists.txt` builds it with `PRPH_GLOW_COLOUR=0`, which leaves the coloured melody
  glow out: the melody glow is always drawn, warm white). Both in `.bss` did not link at first (the ESP32's static DRAM segment `dram0_0_seg` is 180,736 B; the rest of
  internal RAM, the 0x3FFE0000 bank, is heap only). prph_core's shared FFT twiddles (`417d431`) and in-place FFT
  (`249e67c`) took 13.5 KB off Core and 14 KB off Buffers. The `/capture` stream buffer (16 KB) exists only while a
  capture runs; `/status` streams through a static 1 KB buffer (the document is about 9 KB once the event rings are
  full). Task stacks are sized to their measured peaks plus at least 1 KB (the heap tables below); `/status` `tasks`
  gives every task's `stack_free`.
- **`POST /settings?draw_fps=N&brightness=F&silence_gate=0|1`** (any subset; local subnet only;
  all values checked before any is written) writes NVS `draw_fps` / `bright` / `gate` and restarts the unit: the core is
  configured once, at boot. `draw_fps` must be a multiple of the analysis rate (50). Since prph_core `33a26ee` the show has one look: dither (channel-locked), colour hits, clear hits,
  wide hits, inertia and the melody glow are always on and no longer settings; `dither`, `dither_lock`, `beat_blend`, `spark_width`, `colour_hits` and `clear_hits` are now a 400 / "nothing to set". `/status` `settings` and `hybrid.show.*` list what is left.
  **Behaviour change:** the melody glow used to be off by default on the device (NVS `mel_glow`); it is now always drawn, warm white (`PRPH_GLOW_COLOUR=0`). `render_check` renders the one look.
- **OTA valid** only once the LEDs are initialised, the DDP socket is bound and the first frame has been shown.
- **`fw.last_wdt`** (`main/wdt_note.*`, every build): after a task watchdog reset, what the watchdog reported, kept in RTC
  memory across the reset: `missed` (the watched tasks that did not reset it, as the IDF prints on the console), the
  task running on each core, `uptime_ms`, and `ota_busy` / `ota_received`. Also logged once at boot; `null` otherwise.
  **`POST /wdt_test`** (hybrid, local subnet only) holds core 0 for 7 s from httpd to prove it (`missed`: `IDLE0 (CPU 0)`).
- **`POST /profile/reset`** (local subnet only) zeroes the max and 1 s means of `/status` `hybrid.show.stages_us` (the analysis task does it after its next analysis). `hybrid.show.events`: the last 8 analyses over 15 ms and the last 8 late draw iterations (over the wake period: 10 ms at 100 fps, 6 ms at 150; `draw_over_us`), each with its own run time against its wall time and what else ran on its core meanwhile (run-time stats); an analysis event names the three stages furthest over their last-second average, a draw event its segments (lock, begin, render, transmit wait) and the content rendered (ticks, echoes, mood, hit, crash); with counts by kind and cause, and per stage how often it ran over twice its average. `/status` `tasks`: every task's core, priority, run time since boot (`now_us` is the counter), so two polls give each core's idle share, and `stack_free` (bytes never used since boot).
- **IRAM** (`main/linker.lf`): the hot prph_core objects, the draw-side interpolator and core, libm's float `expf`/`powf`/`logf`/`sqrtf`, libgcc's `__divsf3` (the ESP32 has no float divide instruction) are linked into IRAM (since prph_core 367daea, W6, `sinf`/`cosf`/`floorf` run per frame, not per pixel, and are back in flash); FreeRTOS's and the heap's non-ISR functions run from flash to make room (`sdkconfig.hybrid`). Keep at least 8 KB of IRAM free (the build prints it).
- **History:** the esp-dsp FFT backend (`PRPH_FFT_BACKEND=1`, `fft_check` at boot) was removed 2026-11-06 with prph_core M6; the one analysis is the resonator bank, so there is no FFT to check.
- **`render_check`** (`main/render_check.cpp`, at boot, `/status` `render_check`): a fixed loud passage (`main/render_check_features.h`: 50 draws of 288 px, 28 ticks, mood 0.45 with the shadows' offsets on) through `effects::render`, which reads its Gaussians from prph_core's 513-float table, against the host's last frame with an exact `gauss()` (`main/render_check_ref.h`, written by `tools/render_check_ref.sh` in WSL from the vendored core; regenerate it after a re-vendor that touches `effects.cpp`): `max_diff` against `tolerance` 5e-4, `us_loud` the last draw's render time.
- **`POST /button[?set=0|1]`** is the test hook for the physical button (local subnet only; same code path through the
  button task). `/status` `hybrid`: `mode`, `idle_show`, `presses`, `last_nonblack_ms_ago`, `transitions`, `button`,
  `show` (the config, `fps`, `us_analysis`, `us_draw` last/avg/max since the show started, `draw_late`,
  `draw_skipped`, `gate_open`, `gate_db`, `gate_opens`, `stack_free_min` per show task).

**prph_core `1b1e4e1` (2026-11-03, builds clean, no device test yet):** ticks are Dirichlet kernels with converging rings and a beat spark (`Features.lock`, `kFeatureFieldCount` 26; `EffectState` +1.3 KB inside the heap-allocated `Buffers`), and the Kalman clock's measurement step is EPDA. Hybrid app 634,784 B, DRAM 165,528 used / 15,208 free, IRAM 18,369 free.

**Last good (2026-11-09, glow features + 10 A caps): `dist/lt_sh_a01c4ad811_hybrid.bin`** (632,624 B, prph_core `51578da`: vibrato shimmer, long-note bloom, soft landing; show budget `max_ma` 8400 and DDP guard 4200 mA an output for the 5 V 10 A supply), flashed over `/ota`, valid, `render_check` ok (max |diff| 1.8e-07, the loud draw 3.6 ms), heap 91.8 K free / 87.0 K minimum after boot. Device show with music in the room (2026-11-09, 150 fps, gate open, three `/status` polls a minute apart): 150-151 drawn/s, analysis 10.8-11.0 ms avg / 16.8 max (feed bank 4.3, events 1.9, timbre 1.7, tempo 0.6, melody 0.45 ms avg), draw 3.7-4.1 ms avg / 7.2 max, late 218 of 28,962, 1 skipped, 0 queue drops, heap 86.8 K free / 81.9 K minimum, `hy_analyse` stack_free 2,580 B, guard 0 hits (1,736 mA max), no reset. The image before it: `dist/lt_sh_65c04f41ad_hybrid.bin` (the same core, the old 2200 / 1200 caps).

Before that, last good (2026-11-07, tempo floor 67): `dist/lt_sh_d23128be42_hybrid.bin` (627,616 B, prph_core `1e353ee`: `BPM_MIN` 70 -> 67; the image it replaced: `dist/lt_sh_f392290657_hybrid.bin`, landing meter + low chords on prph_core `ef1f7e2`), flashed over `/ota`, valid, `render_check` ok (max |diff| 1.8e-07, the loud draw 3.6 ms), heap 92.5 K free / 92.1 K minimum just after boot.

Before that, last good (2026-11-06, mode shading): `dist/lt_sh_f89c74c3fc_hybrid.bin` (625,696 B, prph_core `e71a407`: mode shading at the subtle strength and the mode reader; the image it replaced: `dist/lt_sh_a2385eb804_hybrid.bin`), flashed over `/ota`, valid, `render_check` ok (max |diff| 1.8e-07, the loud draw 3.6 ms), heap 92.9 K free / 87.9 K minimum after boot. The device draw cost with a minor key sounding is not measured yet (it needs music in the room; host `prph_run --bench` +2.6 us/draw on a mostly-minor vector).

Before that, last good (2026-11-06, one analysis): `dist/lt_sh_a2385eb804_hybrid.bin` (622,208 B, prph_core `b009c25`: the resonator bank is the only analysis, the FFT deleted on both sides; the image it replaced: `dist/lt_sh_965644686d_hybrid.bin`), flashed over `/ota`, valid, `render_check` ok (max |diff| 1.8e-7; the loud draw 3.6 ms), no `fft_check` in `/status`. Quiet room, device show on about a minute each side at 50 Hz: analysis 7.9 -> 6.4 ms avg (max 12.7 -> 11.5), heap free at show start 48.2 -> 92.7 kB, running free/min 43.9/37.6 -> 88.6/82.1 kB, `hy_analyse` stack_free 1324 -> 2872 B. Host: Core 94,056 -> 74,072 B, Buffers 36,784 -> 28,584 B. **Open:** `gate_db` in the quiet room reads about 4 dB higher (about -8.5 dB avg, range -5.5 to -13.9, before; about -4.6 dB, range -3.3 to -5.3, after), closed throughout (opens at +6 dB), outside the 2 dB check in the plan; not yet heard with music. Left dark, `idle_show` 0.

Before that, last good (2026-11-01, lines as lights): `dist/lt_sh_d3e3800bde_hybrid.bin` (638,096 B, prph_core `e7cb0a3`: no bass walk/melody sway, Features walk/walk_weight/melody/melody_pin and onset/loud/kick gone, `kStageCount` one smaller; IRAM 19,013 B free), flashed over `/ota`, valid, `render_check` ok (max |diff| 5.61e-5; the 28-tick loud draw 3.4 ms), `fft_check` ok, heap 30.0 K free / 28.8 K minimum at boot. Lit run at 150 fps, room sound, 5 minutes, one `/status` a minute: 150-151 drawn/s, draw 2.7 ms avg / 6.7 max, late 104 of 47,403, 9 skipped (all in minutes 2-5), analysis 9.7-9.9 / 23.7 then 57.4 ms max (one spike, was 8.2-9.2 / 16.0), heap 24.7 K free / 18.8 K minimum, no reset. `hybrid.show.events` lost `loud` (Features.loud is gone and nothing else carries it). Left dark, `idle_show` 0; NVS unchanged. The image it replaced: `dist/lt_sh_07f3cb6b0e_hybrid.bin`.

Before that, last good (2026-10-30, the rule fold): `dist/lt_sh_07f3cb6b0e_hybrid.bin` (645,136 B, prph_core `87af27e`: one
energy, no Layer A/solo/ducks/tint/swarm/sway clock/white_soft; colour_hits from the picture's own hue), flashed over `/ota`,
valid, `render_check` ok (max |diff| 5.62e-5; the 28-tick loud draw 3.1 ms, was 10.3), `fft_check` ok, heap 28.8 K
minimum at boot; ticks/onset/crash_contrast back in IRAM (13,593 B free). Lit run at 150 fps, room sound, **colour_hits on**,
3 minutes: 149-151 drawn/s, draw 2.7-3.1 ms avg / 6.1 max, late 258 of 27,580 (0.9 %), 0 skipped, analysis 8.2-9.2 /
16.0 ms, heap 24.1 K free / 17.8 K minimum. Left with NVS `colour_hits` 1, `clear_hits` 1, `spark_width` 1.0,
`beat_blend` 0, `idle_show` 0 (dark), `draw_fps` 150. The image it replaced: `dist/lt_sh_bb26e89a3a_hybrid.bin`.

Before that, last good (2026-10-30, clocks and hits): `dist/lt_sh_bb26e89a3a_hybrid.bin` (667,936 B, prph_core `618f68a`: the sway
clock, the beat blend, `spark_width`, `colour_hits`, `clear_hits` as NVS settings; TICK_CONSERVE 2.0, TOP_CALM 0.28, the
softer standing-out lift), flashed over `/ota`, valid, `render_check` ok (max |diff| 5.85e-5; the 28-tick loud draw now
10.3 ms, with colour_hits + clear_hits), `fft_check` ok. Lit runs at 150 fps, room sound, gate open: **with `colour_hits`
on the show cannot keep up** (draw 10.8 ms avg / 13.0 max, 84 drawn/s, every frame late, 5 minutes); with `colour_hits=0`
draw 4.4 / 7.7 ms, 151 drawn/s, late 170 of 20,639 (0.8 %), 0 skipped (2 minutes); analysis 12.7-12.9 / 17.8 ms either way;
heap 20.2 K free / 15.3 K minimum. colour_hits' three blurs per draw are the ~6 ms: the unit is left with NVS
`colour_hits` 0 (the firmware default is still on) until that is made cheaper. `clear_hits` 1, `spark_width` 1.0,
`beat_blend` 0, `sway_clock` 0, `idle_show` 0, `draw_fps` 150, in PC mode. ticks/onset/crash_contrast left IRAM in
`d334dff` (IRAM 10,749 B free). The image it replaced: `dist/lt_sh_038d1343e0_hybrid.bin`.

Before that, last good (2026-10-29, look): `dist/lt_sh_038d1343e0_hybrid.bin` (644,752 B, prph_core `d9eb955`: `white_soft` fixed on,
`dither_lock` an NVS setting, default on), flashed over `/ota`, valid, `render_check` ok (max |diff| 5.84e-5, rendered with
`white_soft` on, the loud 28-tick draw 3.3 ms), `fft_check` ok, `led_errors` 0, `bad` 0, `rx_errors` 0. `POST
/settings?dither_lock=0` then `=1` round-tripped (`settings.dither_lock` and `hybrid.show.dither_lock` false, then true;
`dither_lock=2` is a 400). The `main` task stack is 7,168 B (`CONFIG_ESP_MAIN_TASK_STACK_SIZE`): its peak with the boot
checks is 5,984 B, 1,184 B free (6,144 left 192). 5-minute lit run at 150 fps (room sound, gate open in 1 of 5 polls):
150 drawn/s, late 125 of 45,207 frames (0.28 %), 0 skipped, 0 queue drops, draw 4.2 ms avg / 6.5 ms max, analysis 8.3 /
15.6 ms, **heap 24.0 K free / 19.2 K minimum** (23.5 K largest), no reset. Left dark, `idle_show` 0, `dither` 1,
`dither_lock` 1, `draw_fps` 150. The image it replaced: `dist/lt_sh_e1f913d93d_hybrid.bin`.

Heap (2026-10-29), one lever per image, each a 5-minute lit run at 150 fps (room sound, brightness 0.35), `/status` once a
minute; free and largest with the show on, `min_free` since boot (each image booted by its OTA). On every image the
minimum fell 4-6 K below the steady free during the first two polls after the show started (the `/status` document grows
to about 9 KB as the event rings fill); `show` is the boot-stage mark once the show tasks exist.

| lever | image | heap free / min / largest, show on | boot `show` mark | late (of iterations) |
| --- | --- | --- | --- | --- |
| W6 baseline | `0cb6c641ca` | 17,416 / 12,444 / 16,384 | 26,428 | 35 of 40,058 (0.09 %) |
| `/status` `tasks` `stack_free`, `dither` setting (no heap change) | `a8cee30a7c-dirty` | 17,392 / 12,556 / 16,384 | 26,428 | 18 of 40,035 (0.04 %) |
| + task stacks (7,680 B less) | `a8cee30a7c-dirty` | 24,984 / 18,504 / 23,552 | 34,028 | 27 of 39,366 (0.07 %) |
| + `PRPH_GLOW_COLOUR=0` (Buffers 3,888 B smaller) | `a8cee30a7c-dirty` | 27,028 / 20,676 / 25,600 | 36,076 | 44 of 40,044 (0.11 %) |
| committed | **`e1f913d93d`** | 26,660 / 21,080 / 25,600 | 36,076 | 12 of 40,124 (0.03 %) |

The coloured glow's 3,888 B raised the heap by 2,048 B (boot mark, free and largest alike); the other 1,840 B did not
show up in the internal 8-bit heap. The event recorder's rings (8 per kind, `.bss`) are unchanged.

Task stacks in bytes (used = size - `stack_free`, after a lit 150 fps run and PC mode at 200 fps with the guard
clamping; `hy_analyse`'s peak is `Core::init`):

| task | size before -> after | used | free after |
| --- | --- | --- | --- |
| `hy_analyse` | 9,216 -> 7,680 | 5,944-5,960 | 1,720 |
| `hy_draw` | 7,168 -> 6,144 | 4,632-4,680 | 1,464 |
| `httpd` | 6,144 -> 5,120 (an OTA ran through it) | 2,404-2,468 | 2,652 |
| `ddp_rx` | 4,096 -> 3,072 | 1,940-2,036 | 1,036 |
| `ddp_led` | 4,096 -> 3,072 | 1,932 | 1,140 |
| `emac_rx` (`net.cpp`; the IDF default) | 4,096 -> 2,048 | 868-964 | 1,084 |

Unchanged (free): `button` 3,072 (1,132), `main` 4,096 (336-400; since the look update 7,168, 1,184 free), `tiT` 3,072 (2,448), `esp_timer` 3,584 (2,212),
`Tmr Svc` 2,048 (1,556), `sys_evt` 2,304 (824), `ipc0`/`ipc1` 1,024 (500).

W6 (2026-10-29), 5-minute lit runs, brightness 0.35, numbers m1 -> m5 (240 s) from `/status` once a minute: drawn frames
and late iterations are deltas, CPU per frame is `hy_draw`'s / `hy_analyse`'s run-time delta over the frames (the whole
iteration: lock, begin, render, transmit wait), max since the show started, heap `min_free` since boot. Two conditions,
each run back to back on both images: room sound with no music (the gate shut in every minute), and music played near
the mic (gate open every minute, `gate_db` +1.6 .. +20.8). At 150 fps the draw task wakes every 6 ms for a 6.7 ms
slot, so about one wake in ten finds no new slot (`held`, not late).

| run | image | fps | drawn/s | late (of iterations) | draw CPU / max ms | analysis CPU / max ms | heap free / min | IDLE1 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| room sound, no music, gate open 4 of 5 min (earlier) | `23075085f7` | 100 | 97.5 | 5,861 (25.1 %) | 7.9 / 18.3 | 10.9 / 16.6 | 19.3 K / 12.9 K | 23 % |
| room sound, no music, gate shut | `23075085f7` | 100 | 99.6 | 641 (2.67 %) | 5.8 / 16.2 | 9.0 / 13.9 | 19.2 K / 12.9 K | 42 % |
| room sound, no music, gate shut | `06ca03ad28` (= W6) | 100 | 100.0 | 0 | 2.7 / 6.5 | 8.9 / 14.4 | 17.4 K / 11.0 K | 72 % |
| **music**, gate open | `23075085f7` | 100 | 97.9 | 4,777 (20.3 %) | 8.2 / 14.6 | 12.3 / 16.6 | 19.3 K / 14.4 K | 19 % |
| **music**, gate open | **`0cb6c641ca`** | 100 | 100.0 | **0** | **4.5 / 6.3** | 12.1 / 16.1 | 17.3 K / 12.5 K | 54 % |
| **music**, gate open | **`0cb6c641ca`** | **150** | 150.0 | **17 (0.04 %)** | **4.5 / 6.5** | 12.3 / 16.3 | 17.3 K / 10.9 K | 32 % |

The event recorder's draw segments (lock, begin, render, transmit wait, µs): before, with music, 798 draws over 10 ms
in 4 minutes, each [5, 65-71, 9,900-10,400, 31-131] at mood 0.63 / loud 0.79 with 0-4 ticks (the base pixel pass with
the shadows' offsets: the render segment is the whole cost; the 130 µs waits are `ddp_rx`/`emac_rx` on core 1); after,
at 100 fps none over 10 ms (the render segment's 1 s mean 4.2-4.6 ms); at 150 fps 3 over the 6 ms period in 4 minutes,
render 5.6-6.5 ms on crash frames (crash 1.0, loud 0.79), one with `emac_rx` 2.3 ms beside it. Not measured on the
unit: a 28-tick passage under music (the content heard had 0-4 ticks); `render_check`'s 2.9 ms for 28 ticks stands in.
Heap `min_free` was under the plan's 14 KB bar on the W6 image (10.9-12.5 K, from a dip at minute 1-2 of each show
start, as on W5's image at 12.9-14.4 K); the heap work above took it to 21.1 K with the 513-entry table kept.

Before that, W5's last good (2026-10-29): `dist/lt_sh_23075085f7_hybrid.bin` (635,184 B, prph_core `6ce2894`, esp-dsp 1.8.2),
flashed over `/ota`, valid on every boot; the unit was left on it, dark, `idle_show` 0. Its 10-minute lit profile is the
W5 table's last row: analysis 11.8 ms avg / 17.5 ms max (gate open throughout), draw 6.5 / 12.8 ms, 102 late and 51
skipped of 60,374 frames, 0 queue drops, heap 19.4 KB free / 14.5 KB minimum, IDLE1 33 % and IDLE0 38 % of their cores,
no reset; IRAM 120,183 B used, 10,889 free.

W5 (2026-10-29) measured each step with a lit show run (gate open unless noted, 100 fps, brightness 0.35, room sound;
the strip lit), numbers since IDLE_SHOW start except heap `min_free` (since boot). The room's sound varied between runs
(the gate closes in a quiet room: analysis then 8-9 ms, draw 5 ms), so compare like with like. Through step A-2 the
analysis `max` columns include the `/status` polls themselves (below).

| step | image | analysis avg / max ms | draw avg / max ms | late / skipped / held / q-drop | heap free / min | IDLE1 | run |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 baseline (core f126365) | `eec2eeece4` | 16.7 / 40.0 | 7.4 / 16.9 | 3126 / 153 / - / 68 | 22.3 K / 14.4 K | - | 5 min |
| 1 heap (static 1 KB `/status` stream) | `cb50ffbadd` | 16.4 / 36.7 | 10.4 / 14.7 | 7153 / 428 / - / 204 | 29.6 K / 24.7 K | - | 5 min |
| 2 IRAM, 10 prph_core objects | `3e45497a42` | 13.0-13.7 / 34.9 | 6.6-6.8 / 12.7 | 2793 / 18 / 31 / 7 | 29.8 K / 23.3 K | 9 % | **task_wdt at 78 s and 130 s** |
| A-0 step 2 + instrumentation | `27b13d81c2-dirty` | 14.5 / 34.7 | 9.9 / 13.9 | 7799 / 132 / 145 / 62 | 24.8 K / 20.0 K | 9-13 % | **task_wdt at 150 s** (26 s / 2,611 wakes without a block) |
| A-1 draw loop fixed (`wait_next_wake`) | `27b13d81c2-dirty` | 14.0 / 36.7 | 8.3-9.9 / 16.0 | 13155 / 1911 / 300 / 146 | 24.9 K / 20.0 K | 11-30 % | 5 min, no reset |
| A-2 + interpolator, core, libm, libgcc in IRAM | `27b13d81c2-dirty` | 13.1 / 34.1 | 6.4-9.5 / 14.2 | 5659 / 599 / 29 / 0 | 25.8 K / 20.9 K | 12-32 % | 4 min, no reset |
| A-3 committed A image | `6d8bdfef7b` | 13.2 / 47.6 (open, min 1); 9.0 (shut) | 6.7 / 15.2 (open); 5.0 (shut) | 1214 / 185 / 58 / 0 | 25.8 K / 21.0 K | 28-48 % | **10 min, no reset**; gate shut from minute 2 |
| B esp-dsp (`PRPH_FFT_BACKEND=1`, core 6ce2894) | `6d8bdfef7b-dirty` | 12.1 (open) / 8.2 (shut) / 49.4 | 6.3-8.5 / 16.1 | 663 / 105 / 34 / 0 | 20.9 K / 16.0 K | 34-46 % | 5 min, no reset |
| C `hy_analyse` at 6 | `99d49677f1-dirty` | 11.8 (open) / 8.3 (shut) / **17.4** | 6.4 / 17.1 | 2138 / 264 / 39 / 0 | 20.8 K / 15.9 K | 13-39 % | 5 min, no reset, no analysis over 22 ms |
| E event recorder (10 ms draw / 15 ms analysis cut) | `f2b5e04440-dirty` | 11.9 (open) / 8.3 (shut) / 17.0 | 9.5 / 16.5 | 11619 / 1235 / 10 / 0 | 16.8 K / 12.0 K | 8-14 % | 5 min, no reset; findings below |
| D-1 committed image, 16-event rings | `9f9a82cbcf` | 11.6-12.2 (open throughout) / 27.7 | 6.4-9.5 / 17.6 | 11859 / 1242 / 39 / 0 | 17.6 K / 11.2 K | 8-33 % | **10 min, no reset**; all 28 analyses over 15 ms at the poll minutes (`tiT` 1.2-3.8 ms + `emac_rx`) |
| **D-2 final: event rings of 8** | **`23075085f7`** | **11.8 (open throughout) / 17.5** | **6.5 / 12.8** | **102 / 51 / 43 / 0** | **19.4 K / 14.5 K** | **33 %** | **10 min, no reset**; 25 analyses over 15 ms, 22 at the poll minutes (`tiT` + `emac_rx`); 72 draws over 10 ms, none preempted, all with 16-32 ticks |

Step 2's reset, found in A: `hy_draw`'s `xTaskDelayUntil` on an absolute grid never blocked again once a draw body had
overrun the 10 ms period (the grid fell behind the tick count; every call returned at once until the deficit was paid
back at period - body per iteration, each rendering a stale slot). A lit, loud show renders in about 10 ms, so core 1
ran flat out for tens of seconds, IDLE1 never fed the task watchdog, and the unit reset. `wait_next_wake` (above) fixes
the loop; IDLE1 stays watched. Faster draws (IRAM) made it worse only in that the body hovered at the period.

The draw is content-bound, not interfered with. The event recorder's 5-minute run (`f2b5e04440-dirty`, the strip lit):
2,457 draw iterations over 10 ms, 2 of them with another task running on core 1 (`emac_rx` 1-2 ms, `ipc1`, `ddp_rx`); in
every one the render segment itself was 9.9-10.9 ms (lock 5-90 µs, begin 80-250 µs, transmit wait 30-300 µs), at mood
0.56-0.68 with **no ticks, no hit, no crash** (`effects.cpp`'s base per-pixel pass: with the shadows' offsets on, each of
288 pixels costs 3 sinf + 3 expf + about 6 float divides + 2 HSV conversions); the one 14.6 ms frame carried 28 ticks at
loud 0.78. With the gate shut (quiet room, mood low) the same frame takes 5.0 ms. So on a lit, busy passage 100 fps
runs late in bursts (31 % of one minute, 0.2 % of the next; each late frame skips a slot: about 90 fps there). A cheaper
render is prph_core work (the shadows' sinf/expf per pixel), not placement.

The analysis is deterministic once the polls are above it: in the same run 5 analyses of 15,000 passed 15 ms (17.0 ms
max), 3 of them with `emac_rx`/`tiT` running (the keep-alive traffic). The per-stage "over twice its average" counts
(analyzer 848, melody 843, tempo 341 of 15,000 analyses) are the gate opening (analyzer and melody go from 40 µs shut to
650-2,100 µs open, and the last-second average lags) and the tempo stage's own burstiness on onsets, not interference.

Like for like (gate shut / gate open), esp-dsp took the analysis from 9.0 / 13.2 ms (`6d8bdfef7b`) to 8.2 / 11.8 ms:
pitch fft 2.06 -> 1.48 ms, analyzer 0.97 -> 0.66, gate 0.87 -> 0.66, feed wide 2.07 -> 1.87 (shut: 1.49 -> 1.32).
Run-to-run differences in the averages are the room's sound (the gate state), not the image: the A-3 10-minute run was
quiet from minute 2 (9.0 ms, 0.1 % late), B's and C's runs had music in most minutes (11.8 ms, 1-31 % late by minute).
Heap `min_free` 21.0 -> 15.9 KB: esp-dsp's 4 KB twiddle table in `.bss`, plus the first recorder's 1.3 KB task snapshot
on the heap at each show start (now status.cpp's static array).

The analysis `max`: B's event recorder shows every analysis over 22 ms coinciding with a `/status` poll, with httpd
(8-25 ms, same priority 5 as `hy_analyse`, time-sliced against it), lwIP's `tiT` (3-12 ms, priority 18), `emac_rx` and
`sys_evt` running on core 0 meanwhile; the stage that holds the max is whichever was running (gate, timbre, pitch fft,
melody). Nothing polls `/status` in normal use (the console line renders without the network), so the show itself does
not see these. Step C puts `hy_analyse` at 6, above httpd.

`/status` and the console line stream through one static 1 KB buffer (`JsonW` sink, `httpd_resp_send_chunk`; chunked
body, same JSON): no 8 KB / 6 KB malloc, so the minimum rose by 10 KB (step 1). B's esp-dsp twiddle table (4 KB `.bss`)
and the spike recorder's task list took 5 KB of it back.

Before that (2026-10-29, W4): `dist/lt_sh_af2f024a83_hybrid.bin` (604,432 B, prph_core `e26c452`: `kMaxLeds` 360, per-stage
timing), flashed over `/ota`, valid on every boot. Profiled 2026-10-29, 10 min with sound in the room (gate open
throughout), 100 fps, brightness 0.35: analysis 16.5 ms avg / 41.7 ms max (of 20 ms), with no single stage owning the
max (every stage's max is 1-8 ms, analyse total = sum of stages, so the time is lost inside stages: preemption or cache);
draw 7.4 ms avg / 16.1 ms max (of 10 ms), 19,023 late, 1,246 skipped, 609 queue drops, in bursts; mic 0 overflows,
0 short reads; heap 22.0 KB free with the show on, **minimum 8,008 B**, largest 20,480. It adds `/status` `hybrid.show.stages_us` (per Core stage: last, 1 s avg, max since IDLE_SHOW or `POST /profile/reset`;
`feed_sum`/`analyse_sum` beside the spans' own `feed total`/`analyse total`). Boot heap free 154,808 (largest 110,592);
after boot 27,248 free (largest 25,600), 10 KB less than below: Core and Buffers grew. Previous image kept as
`dist/known_good/lt_sh_cb8e093c15_hybrid_RUNNING_BEFORE_PROFILE.bin`.

Before that (2026-10-28 late night): `dist/lt_sh_cb8e093c15_hybrid.bin` (595,936 B, prph_core `249e67c`), flashed
over `/ota`, valid on every boot. Measured on the unit:
- RAM: boot heap free 156,376 B (largest 110,592); after boot 37,368 free (largest 34,816); with the show running
  32,208 free, minimum 25,828, largest 31,744. Static DRAM 150,768 of 180,736 B.
- Show at 100 fps, brightness 0.004 (lights effectively off), quiet room, 90 s: analysis 10.6 ms avg / 34.2 ms max
  (of 20 ms), draw 5.5 ms avg / 13.1 ms max (of 10 ms, overlapped with the 4.4 ms transmit), 101 fps, 5 late,
  3 skipped, 6 held, 0 queue drops, 0 stalls. Stack never used: `hy_analyse` 3,436 of 9,216, `hy_draw` 2,776 of 7,168.
  `draw_fps` 100 in NVS: 200 needs the draw under 4 ms. `leds.refresh_us_max` now includes the render the draw task
  overlaps with its transmit (13 ms), not the wire time alone.
- Silence gate in the quiet room: closed, `gate_db` -4.6 .. -15.3 dB (opens at +6); `gate_opens` 1 per run (the mic's
  start-up transient, `max_abs` 32768).
- PC mode with `fps_test` at 200 fps, 1/255 blue: displayed 196-200, 0 and 5 dropped per 10 s.
- The image it replaced: `dist/known_good/lt_sh_87a5faa833_hybrid_RUNNING_BEFORE_SHOW.bin` (the placeholder hybrid;
  `/ota` it to go back); before that `dist/known_good/lt_sh_ccc2e318c0_ddp_RUNNING_BEFORE_HYBRID.bin` (the `ddp` variant).
- Left with `idle_show` 0 (IDLE_DARK), `bright` 0.35, `draw_fps` 100 in NVS. Untested: the physical button, a real long
  press, a power cut with `idle_show` on, the look itself (only the numbers were read, at minimum brightness, with no
  music: a quiet room keeps the gate closed, so the draw cost under real music is not measured), an all-night run (the
  clock's drift handling, the show-time rebases).

## The home build (`--home`, `CONFIG_PRPH_HOME`)

The second GL-C-618WL, for ONE 180-LED COB strip at home on a 3 A supply (Cameron 2026-11-13): the `hybrid` build with `sdkconfig.home` on top.

- **Dark at every power-up; the button turns the show on and off** (a short press, under 600 ms; polled every 10 ms,
  50 ms debounce). Not saved: every power-up is dark. `POST /button[?set=0|1]` is the same press. NVS `idle_show` is not
  used. (2026-11-13 to -16 the button stepped five fixed gains instead; Cameron preferred the gain to adapt.)
- **The gain adapts: `prph::AutoGain`** (`Config::auto_gain`, prph_core `auto_gain.h`). It tracks the median level of the
  music over the last minutes, as the calibrated gain alone would give it, and sets the offset that puts it at -22.5 dB,
  the middle of the swing's window (seven real recordings at loopback level: pooled median -22.7 dB). It learns only
  from music: the gate open and the tempo known, so talk and a quiet room do not lift it. Moves at most 2.4 dB a minute
  once it has heard 20 s of music (fast before that), within +-12 dB of the calibrated gain; kept when the show is
  switched off and on, cleared at power-up. `/status` `hybrid.show.gain` (now), `gain_base`, and `auto_gain`
  (`offset_db`, `median_db`, `learned_s`, `target_db`).
- **One strip, 180 LEDs, 2.7 A.** `n_leds` 180 + 0, `n_virtual` 180: the whole picture drawn at the strip's length (as
  the PC's mono show draws one picture per strip), and output 2 (GPIO 12) sends the same LEDs as output 1 (GPIO 16), so
  the strip works on either. The show's limiter `max_ma` 2700 and the hard guard `CONFIG_PRPH_GUARD_MA` 2700 both count
  that one strip. Every `hybrid` build runs the guard on the show's frames too, not only on DDP frames. Brightness 0.48.
- **150 fps** (default in this build): 180 LEDs take 5.4 ms on the wire, inside 150's 6.7 ms; 200 (5 ms) cannot fit.
  Measured 2026-11-13, 30 s lit: 151 drawn/s, 3 late, draw 2.5 ms avg / 3.6 max, refresh 5.5 ms max.
- Hostname `lt-sh-home`; `/status` `fw.home` is true. With no Ethernet it runs as is; USB-C is then the update path.
- First flash over USB-C only (the merged image at 0x0); `/ota` works once lt_sh is on it.
- **One OTA watchdog reset (2026-11-13), cause not confirmed:** one `/ota` of `c1f13e297e` with the show running ended in
  a `task_wdt` reset mid-transfer (no reply, old image kept, no console captured). Eleven retries did not repeat it: show on,
  the gate forced open (`silence_gate=0`), after 40 s captures, and into a slot still holding WLED's bytes (that erase
  took 9.1 s against 7.7). `/wdt_test` showed that one task at httpd's priority holding core 0 for 5 s starves IDLE0
  even with the show's analysis running, which is what an OTA loop that never blocks would do, so the loop now waits one
  tick per chunk (a precaution: the upload takes about 9 s). If it happens again, `fw.last_wdt` names the task.

## Settings

Defaults in `main/settings.cpp` (this unit's wiring and the PC's `[wled]` defaults); NVS namespace `lt_sh`
overrides them: `n_leds0`/`n_leds1` (144 + 144, one strip), `n_virtual` (288), `max_ma`
(8400: 4.2 A an output on the 10 A supply; the DDP guard `kGuardMa` is 4200 an output), `ma_led`, `idle_ma`, `gain` (`MIC_GAIN`), `an_hz` (50, or 25), `mic_right`
(PDM slot, left by default), and in the hybrid build `idle_show` (the button), `draw_fps` (100), `bright` (0.48) and
`gate` (on), the last three written by `POST /settings`. Since prph_core `33a26ee` (one look) the old NVS keys `mirror`, `mel_glow`, `col_clock`, `dither`, `dlock`, `blend`, `swidth`, `chits` and `clhits` are no longer read (left on the devices, ignored).

## Float flags

All of `main/` and `prph_core` compile with `-O2 -fno-fast-math -ffp-contract=off`, as the desktop build does.
Measured with the IDF 5.5.6 toolchain (GCC 14.2.0, `tools/fma_probe.py`): at plain `-O2` (and `-Os`) the ESP32
build **does** emit fused `madd.s`/`msub.s` for `a*b+c`, `c-a*b` and an axpy loop; `-ffp-contract=off` removes
all of them, and the project's objects contain none. `-mno-fused-madd` is a deprecated alias that only warns, so
it is not used. The precompiled newlib `libm` (`powf`, `logf`, `expf`, `sinf`, `cosf`) does use `madd.s`
internally; no compiler flag changes that.
