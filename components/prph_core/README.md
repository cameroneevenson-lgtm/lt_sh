# prph_core

Portable C++17 core of the ESP32 port of the WLED show (`docs/ESP32_PORT_PLAN.md`). Python in `prph_strk/`
stays the reference; this is checked against it frame by frame.

Rules: `float` only (no `double`), no allocation in the frame path (all arrays live in `Buffers`), no
ESP-IDF or FreeRTOS includes outside the `if(ESP_PLATFORM)` block of `CMakeLists.txt`. Constants come from the
generated `prph_constants.h` and `prph_mic_curve.h`; never edit or retype them.

## Layout
- `include/prph/`: `core.h` (init/feed/analyse/render), `buffers.h`, `config.h`, `features.h` (POD mirror of
  `wled_types.Features`), `interpolator.h`, `output.h` (gamma LUT, limiter, GRB), `fft.h` (own radix-2 real FFT,
  1024 and 2048).
- `src/`: library sources plus `prph_run.cpp` (JSONL runner) and `sha1.h` (frame hashes, tool only).
- `tests/test_main.cpp`: `prph_tests`.

Core, Interpolator and output are stubs until the leaf ports land; the FFT is real.

## Build and test (local, no CI)
    python tools/build_core.py [--clean] [--contract off|on|fast] [--no-smoke]

CMake + Ninja from `C:\Users\athankachan\tools\buildvenv\Scripts`, GCC from `...\tools\mingw64\bin`
(override with `PRPH_BUILDVENV`, `PRPH_MINGW_BIN`). Flags `-O2 -fno-fast-math -ffp-contract=off`, C++17.
Output in `prph_core/build/` (gitignored). Clang should work but is untested (not installed).
The script also writes a numpy `rfft` reference (`tools/fft_reference.py`) for the FFT test and runs a
`prph_run` + `tools/parity_compare.py` self-comparison smoke.

## Parity
    prph_run tests/vectors/NAME.s16 --out cpp.jsonl     # s16le 22050 Hz mono, x / 32768; --f32 for raw float32
    python tools/parity_compare.py reference.jsonl cpp.jsonl

The reference side (`tools/esp_profile.py`) is task 2b's. Tolerances are in `parity_compare.py`.

## Firmware
As an IDF component the same `CMakeLists.txt` calls `idf_component_register` (sources, `include` and `.`).
