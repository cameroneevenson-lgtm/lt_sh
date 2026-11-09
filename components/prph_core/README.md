# prph_core

Portable C++17 core of the ESP32 port of the WLED show (`docs/ESP32_PORT_PLAN.md`). Python in `prph_strk/`
stays the reference; this is checked against it frame by frame.

Rules: `float` for the signal path. `double` only where a time must follow the Python's float64 to the frame: the
clocks summed from dt whose window edges fall on frame edges (OnsetDetector, Mood, Entrance, Rise's age: the same
`now += dt` and the same tests, against the `*_F64` constants), the effects' spark times, and the event detector's band
table and centroid (`events.cpp`: once at init and once per fired event), and the bar meter's bars-heard test
(`kalman.cpp` `bar_eligible`: `(now - t0) * bpm / 60` against `BAR_MIN_BARS * k + BAR_BARS_EDGE`, so the time
difference is exact as in the Python). No allocation after
`Core::init` (the analysers live in `Core`, the draw state in `Buffers`), no ESP-IDF or FreeRTOS
includes outside the `if(ESP_PLATFORM)` block of `CMakeLists.txt`. Constants come from the generated
`prph_constants.h` and `prph_mic_curve.h`; never edit or retype them.

## Layout
- `include/prph/`: `core.h` (the firmware's API: init, restart, feed/analyse/push per hop, render per draw; its
  header says how to call it), `buffers.h`, `config.h`, `features.h` (POD mirror of `wled_types.Features`), `events.h` (`prph::Event`, the one-flash
  contract of `docs/M3B_PLAN.md`, and `prph::Events`, the one detector of every heard flash: it reads the bank's
  sub-block band powers and replaces the old ticks, wide hits and crash), one header
  per ported module (analyzer, onset, tempo, kalman, mood, events, timbre, harmony, contrast, pitch,
  effects, inertia, interpolator, output, resonator). There is no FFT (gone at M6, docs/M4_M7_PLAN.md).
  `resonator` is the multirate resonator bank (docs/RESONATOR_PLAN.md), the one analysis: `Core` feeds it the raw samples,
  reads it each analysis, and every analyser steps on that readout; the device's silence gate sums its raw bin powers
  against the calibrated room floor (`core.h`).
  `kalman` is the beat clock with its hybrid EPDA measurement step (the onsets of one beat's window weighed jointly
  against "none is the beat", fixed at 8 candidates a window), with the groove and the bar meter beside it (`BarState`,
  1,424 B: how many tracker beats make a bar and where the one is, from the events' strikes folded on every k of
  `BAR_KS`, decided on the tracker's recompute tick; the groove runs on the bar's k, docs/BAR_ACCENT_PLAN.md). The clock's
  rebase of theta (8 beats) is not a whole bar at k = 3, 5, 6, 7, so the groove and the bar meter place everything at
  `(x - base) mod k` (`bar_frame`), `base` moving with every rebase and kept within one lcm(`BAR_KS`) = 420 beats of 0;
  at k = 2 and 4 that is `x mod k` bit for bit. `effects` draws every flash (the events' strikes and top-ups, and the echoes) as collapsing
  Dirichlet kernels (a 64-hit ring buffer in `EffectState`, the kernel by rotation and the Chebyshev recurrence, no libm
  per pixel), with the beat spark scaled by `Features.phase_sure`
  (the clock's phase confidence), and the bar accent last: the whole strip dimmed by `bar_swell` (a raised cosine each side
  of the one, `1 - BAR_SWELL_DEPTH x bar_sure x (1 - b)`, exactly 1 while `bar_sure` is 0) after `_final`'s division, and
  the hue's key and chord latched on the one (`bar_colour`) while a bar is confirmed. The rise (`mood.h` `Rise`,
  docs/DYNAMIC_CONTRAST_PLAN.md: the level over the song's own last ~15 s, `Features.rise`) lifts the whole strip's energy
  to `RISE_LIFT x rise` and every heard strike's strength by `RISE_STRIKE x rise` (`rise_energy`, `heard_strength`), and its
  upward crossing of `RISE_HIT` opens a one-shot window for Mood's drop accent. The swing (`mood.h` `Swing`,
  docs/SONG_CONTRAST_PLAN.md: the level eased over `SWING_NOW_S` mapped -1..1 between `SWING_QUIET_DB` and `SWING_LOUD_DB`,
  `Features.swing`) lifts the energy to `SWING_LIFT x max(0, swing)` and every heard strike by `SWING_STRIKE x max(0, swing)`,
  and at its quiet end lowers the chase's ceiling by `SWING_DIM` and the strikes' floor by `SWING_STRIKE` of their share
  (`swing_energy`, `swing_dim`, `strike_floor`); exactly today's frame at swing 0.
- `src/`: library sources (`events.cpp` and `contrast.cpp` among them) plus `prph_run.cpp` (the JSONL runner, `Core` end to end) and `sha1.h` (frame hashes, tool only).
- `tests/test_main.cpp`: `prph_tests` (output, `Core`: restart, the clock rebases, the silence gate on the bank);
  `tests/test_<module>.cpp`: each module against its Python dump (`tools/unit_vectors/<module>.py`, written into
  `build/unit/<module>/`; an older layout's dump is refused, never misread). `test_bar` is the bar meter and the groove on
  its k (`kalman.cpp`) against `tools/unit_vectors/bar.py`.

## The look
One look, Cameron's, as the Python show (2026-11-03: every switch for it is gone on both sides). Always on: the Kalman beat
clock (the only clock, EPDA association) and the groove, the rainbow, the music's colours, the melody glow, the interlaced
and sprung drawing, coloured and clear hits (every flash one collapsing Dirichlet kernel from `events.h`, the beat spark), and the locked dither in the output stage. `Config` keeps only the
installation's settings (rates, LEDs, current budget, gamma, brightness, the mic curve and gain, the silence gate). The one build switch is `PRPH_GLOW_COLOUR` (default 1): 0 draws the melody glow warm white instead of in the
picture's colour and saves about 3.9 kB of `Buffers`; lt_sh builds with 1 (since 2026-11-04), as every parity run does.

## Build and test (local, no CI)
    python tools/build_core.py [--clean] [--contract off|on|fast] [--no-smoke] [--no-long] [--no-g2] [--jobs N]

CMake + Ninja from `C:\Users\athankachan\tools\buildvenv\Scripts`, GCC from `...\tools\mingw64\bin`
(override with `PRPH_BUILDVENV`, `PRPH_MINGW_BIN`). Flags `-O2 -fno-fast-math -ffp-contract=off`, C++17.
Output in `prph_core/build/` (gitignored). Clang should work but is untested (not installed).
Green means: `prph_tests`, every module's parity test, and G2. On this PC the antivirus blocks `prph_tests.exe` (the
link cannot write it), so build with `cmake --build prph_core/build -- -k 0`, run each `build/test_<module>.exe` after its
`tools/unit_vectors/<module>.py`, and run G2 on its own (`run_g2` in `tools/build_core.py`).

## Parity (G2)
    prph_run tests/vectors/NAME.s16 --hz 50 --draw-fps 100 --variant default [--brightness 0.35] --out cpp.jsonl
    python tools/esp_profile.py tests/vectors/NAME.s16 --analysis-hz 50 --draw-fps 100 --variant default [--brightness 0.35] --round-f32 -o py.jsonl
    python tools/parity_compare.py py.jsonl cpp.jsonl

`--round-f32` rounds what the device holds as float32 at the module boundaries (the tracker's inputs, the show times,
the Features drawn, the float frame), as each module's own reference is fed; the classes are unchanged, and the
frame edges a float32 device cannot decide as float64 does are moved a hair, on both sides (`f32_time_edges`: the
effects' time edges; `f32_clock_edges`: the EPDA window's close, `kCloseEdge`). Tolerances and
the dither rule (the frames are always dithered) are in `parity_compare.py`. `build_core.py` runs every vector at 50 Hz
analysis and 50, 100, 150 and 200 fps, at brightness 0.35 at 100 fps (`default+dim`), with the mic curve at 100 fps
(reported only), and once against the float64 reference (reported only).

## Firmware
As an IDF component the same `CMakeLists.txt` calls `idf_component_register` (sources, `include` and `.`).
