# prph_core

Portable C++17 core of the ESP32 port of the WLED show (`docs/ESP32_PORT_PLAN.md`). Python in `prph_strk/`
stays the reference; this is checked against it frame by frame.

Rules: `float` for the signal path. `double` only where a time must follow the Python's float64 to the frame: the
clocks summed from dt whose window edges fall on frame edges (OnsetDetector, Mood, Entrance, Ticks: the same
`now += dt` and the same tests, against the `*_F64` constants) and the wide hits' spark times. No allocation after
`Core::init` (the analysers live in `Core`, the draw state and the FFT scratch in `Buffers`), no ESP-IDF or FreeRTOS
includes outside the `if(ESP_PLATFORM)` block of `CMakeLists.txt`. Constants come from the generated
`prph_constants.h` and `prph_mic_curve.h`; never edit or retype them.

## Layout
- `include/prph/`: `core.h` (the firmware's API: init, restart, feed/analyse/push per hop, render per draw; its
  header says how to call it), `buffers.h`, `config.h`, `features.h` (POD mirror of `wled_types.Features`), one header
  per ported module (analyzer, onset, tempo, kalman, bar_tracker, beat_blend, sway, mood, ticks, timbre, harmony, crash_contrast, pitch,
  wide_hits, effects, inertia, interpolator, output), `fft.h` (own radix-2 real FFT, 512, 1024 and 2048).
- `src/`: library sources plus `prph_run.cpp` (the JSONL runner, `Core` end to end) and `sha1.h` (frame hashes, tool only).
- `tests/test_main.cpp`: `prph_tests` (FFT, output, `Core`: restart, the clock rebases, the silence gate);
  `tests/test_<module>.cpp`: each module against its Python dump (`tools/unit_vectors/<module>.py`).

## Build and test (local, no CI)
    python tools/build_core.py [--clean] [--contract off|on|fast] [--no-smoke] [--no-g2] [--jobs N]

CMake + Ninja from `C:\Users\athankachan\tools\buildvenv\Scripts`, GCC from `...\tools\mingw64\bin`
(override with `PRPH_BUILDVENV`, `PRPH_MINGW_BIN`). Flags `-O2 -fno-fast-math -ffp-contract=off`, C++17.
Output in `prph_core/build/` (gitignored). Clang should work but is untested (not installed).
Green means: `prph_tests`, every module's parity test, and G2.

## Parity (G2)
    prph_run tests/vectors/NAME.s16 --hz 50 --draw-fps 100 --variant live --out cpp.jsonl
    python tools/esp_profile.py tests/vectors/NAME.s16 --analysis-hz 50 --draw-fps 100 --variant live --round-f32 -o py.jsonl
    python tools/parity_compare.py py.jsonl cpp.jsonl --dither      # --dither for the live look

`--round-f32` rounds what the device holds as float32 at the module boundaries (the tracker's inputs, the show times,
the Features drawn, the float frame), as each module's own reference is fed; the classes are unchanged. Tolerances and
the dither rule are in `parity_compare.py`. `build_core.py` runs every vector for both looks at 50 Hz analysis and 50,
100 and 200 fps, and once with the mic curve.

## Firmware
As an IDF component the same `CMakeLists.txt` calls `idf_component_register` (sources, `include` and `.`).
