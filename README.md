# lt_sh

Standalone ESP-IDF firmware that runs the prph_strk music light show on a WLED-class ESP32 LED
controller (Gledopto GL-C-618WL reference unit) with its own PDM microphone: no PC, no WLED.

- The show itself is `prph_core` (portable C++17), which lives in `prph_strk/prph_core` next to the
  Python reference it is checked against frame for frame, and is vendored in here by script.
- Plan, budgets, gates and the trial/revert procedure: `prph_strk/docs/ESP32_PORT_PLAN.md`.
- Branch `wled-reference` (and this branch's history before the first lt_sh commit): upstream WLED
  `main` at 20e7a71 plus all tags, reference only.

Status: **G1a skeleton**. Ethernet, `/status`, `/capture`, `/ota` with rollback, the two LED outputs with the
startup sweep, the PDM reader and the G1b benchmarks build; `prph_core`'s `analyse`/`render` are still stubs.
Nothing here has run on hardware yet (G1b).

## Layout

The IDF project is the repo root.

| Path | What |
| --- | --- |
| `CMakeLists.txt` | the project; pins ESP-IDF to exactly 5.5.6; app version = the lt_sh commit (+`-dirty`) |
| `sdkconfig.defaults` | 240 MHz, both cores, -O2, rollback on, task WDT panic, Ethernet RMII clock in on GPIO 0, RMT ISR in IRAM |
| `sdkconfig.nospike`, `sdkconfig.never_valid` | overlays for the two other build variants |
| `partitions.csv` | 4 MB: nvs, otadata, `ota_0` + `ota_1` of 0x1E0000 each, no factory slot |
| `main/` | the firmware glue: `app_main`, `settings` (every pin and the NVS settings), `net`, `mic`, `capture`, `leds`, `show` (the two tasks, seqlock), `http`, `ota`, `status`, `bench` |
| `components/prph_core/` | **vendored**, never edited here: `tools/vendor_core.py` copies it from a prph_strk commit and records it in `VENDORED_FROM.txt` / `prph_vendor.h` |
| `tools/build.py` | the local build (no CI) |
| `tools/vendor_core.py` | re-vendor prph_core (`--rev`, `--check`) |
| `tools/fma_probe.py` | re-runs the fused multiply-add check |

## Build (local; nothing is flashed)

From PowerShell or cmd with the system python (`idf_tools.py` refuses Git Bash):

    C:\Users\athankachan\AppData\Local\Programs\Python\Python312\python.exe tools\build.py            # G1b spike build
    ... tools\build.py --no-spike       # without benchmarks and test pattern (build_nospike/)
    ... tools\build.py --never-valid    # the OTA rollback test build (build_never_valid/)
    ... tools\build.py --clean          # from scratch

It applies `idf_tools.py export --format key-value` to its child environment (IDF at
`C:\Users\athankachan\esp\v5.5.6\esp-idf`, override with `LT_SH_IDF_PATH`), runs `idf.py build`, `merge-bin` and
`size` with the IDF venv's python, and writes to `dist/`:

- `lt_sh_<ver>_merged.bin`: bootloader + partition table + otadata + app, for `write_flash 0x0` over USB-C;
- `lt_sh_<ver>.bin`: the app alone, for `POST /ota`;

then prints the app size against the 0x1E0000 slot. A clean build takes about 6 minutes, an incremental one
under 30 s.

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

`/status` carries: firmware (version, IDF, prph_core commit, reset reason), uptime, heap (now, minimum, largest
block, and at each boot stage), Ethernet, the show (µs per analysis and per draw, late frames, bpm, mood),
the mic (state, measured rate over 10 s, RMS and peak over 1 s, overflows), the calibration curve
(`MIC_MEASURED`, its capture hash, a CRC-32 of the compiled tables), the LED outputs (refresh µs, errors), the
capture, OTA state, the settings with every pin, and with the spike build the benchmarks (`bench`).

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
