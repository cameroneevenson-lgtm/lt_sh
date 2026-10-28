# lt_sh

Standalone ESP-IDF firmware that runs the prph_strk music light show on a WLED-class ESP32 LED
controller (Gledopto GL-C-618WL reference unit) with its own PDM microphone: no PC, no WLED.

- The show itself is `prph_core` (portable C++17), which lives in `prph_strk/prph_core` next to the
  Python reference it is checked against frame for frame, and is vendored in here by script.
- Plan, budgets, gates and the trial/revert procedure: `prph_strk/docs/ESP32_PORT_PLAN.md`.
- Branch `wled-reference` (and this branch's history before the first lt_sh commit): upstream WLED
  `main` at 20e7a71 plus all tags, reference only. It lives on origin: `git fetch origin wled-reference`.
- The desk unit runs the **`ddp` build** day to day: a DDP receiver for the PC tray's show in place of WLED
  (`docs/DDP_RECEIVER_PLAN.md`; its "Review fixes" section is binding).

Status: **G1a skeleton**. Ethernet, `/status`, `/capture`, `/ota` with rollback, the two LED outputs with the
startup sweep, the PDM reader and the G1b benchmarks build; `prph_core`'s `analyse`/`render` are still stubs.
Nothing here has run on hardware yet (G1b). The `ddp` variant (the DDP receiver, below) builds; not yet flashed.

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
The copy here is prph_strk `84edc4f`. Newer prph_core (from `f019e85`) does not yet configure as an IDF
component: its `file(GLOB ... CONFIGURE_DEPENDS)` fails when IDF runs the component's CMakeLists in script mode,
and `src/onset.cpp` trips IDF's `-Werror=maybe-uninitialized`. Both are fixed in prph_strk, not here.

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
  `incomplete`. Before it is handed over, each output is clamped to 1200 mA (WLED's estimate,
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
- **Show tasks** (`hy_analyse` core 0, `hy_draw` core 1, priority 5) are created once and parked on an event group
  outside IDLE_SHOW (no mic CPU: `mic::stop()` disables the I2S channel, `start()` re-enables it). The draw task renders
  the next frame into the second grb buffer while the first is on the wire; show time rebases at each start.
- **The picture is a PLACEHOLDER** (a minimum-level white bar following the mic) until prph_core's render is ported;
  `/status` `hybrid.show.placeholder` says so.
- **OTA valid** only once the LEDs are initialised, the DDP socket is bound and the first frame has been shown.
- **`POST /button[?set=0|1]`** is the test hook for the physical button (local subnet only; same code path through the
  button task). `/status` `hybrid`: `mode`, `idle_show`, `presses`, `last_nonblack_ms_ago`, `transitions`, `button`,
  `show` (`fps`, `us_analysis`, `us_draw` last/avg/max since the show started).

**Last good (2026-10-28 night):** `dist/lt_sh_87a5faa833_hybrid.bin` (486,080 B), flashed over `/ota`, valid after
three restarts. PC mode measured with `fps_test` at 1/255 blue: displayed 62 / 102 / 152 / 202 fps for 60 / 100 / 150 /
200 sent, 0-9 dropped per 10 s (the ddp build: 1-7). The image it replaced: `dist/known_good/lt_sh_ccc2e318c0_ddp_RUNNING_BEFORE_HYBRID.bin`
(the `ddp` variant, `/ota` it to go back). Untested: the physical button, a real long press, a power cut with
`idle_show` on (a restart with it on was tested; the cut itself was not), the show on a real core.

## Settings

Defaults in `main/settings.cpp` (this unit's wiring and the PC's `[wled]` defaults); NVS namespace `lt_sh`
overrides them: `n_leds0`/`n_leds1` (144 + 144, one strip), `mirror` (off), `n_virtual` (144), `max_ma`
(2200), `ma_led`, `idle_ma`, `gain` (`MIC_GAIN`), `mel_glow`, `col_clock`, `an_hz` (25 or 50), `mic_right`
(PDM slot, left by default). Nothing writes NVS yet (no `POST /settings`).

## Float flags

All of `main/` and `prph_core` compile with `-O2 -fno-fast-math -ffp-contract=off`, as the desktop build does.
Measured with the IDF 5.5.6 toolchain (GCC 14.2.0, `tools/fma_probe.py`): at plain `-O2` (and `-Os`) the ESP32
build **does** emit fused `madd.s`/`msub.s` for `a*b+c`, `c-a*b` and an axpy loop; `-ffp-contract=off` removes
all of them, and the project's objects contain none. `-mno-fused-madd` is a deprecated alias that only warns, so
it is not used. The precompiled newlib `libm` (`powf`, `logf`, `expf`, `sinf`, `cosf`) does use `madd.s`
internally; no compiler flag changes that.
