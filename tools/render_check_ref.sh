#!/usr/bin/env bash
# Regenerates main/render_check_ref.h from the VENDORED prph_core (components/prph_core) with the host's g++ (WSL or
# Linux; the desktop's Datto quarantines host prph_core binaries on Windows):
#     wsl.exe -d Ubuntu-24.04 -- bash /mnt/c/Tools/lt_sh/tools/render_check_ref.sh
# Two builds in a temp dir, same flags as prph_core's desktop build (-O2 -fno-fast-math -ffp-contract=off): one with
# effects.cpp's gauss() replaced by std::exp(-0.5f * u) (the exact reference: the header), one as vendored (the table);
# prints the host's max |table - exact| over the frame, the gap the device's check should land near.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
CORE="$REPO/components/prph_core"
COMMIT="$(sed -n 's/^commit: //p' "$CORE/VENDORED_FROM.txt")"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
FLAGS=(-std=c++17 -O2 -fno-fast-math -ffp-contract=off -I"$CORE/include" -I"$CORE" -I"$REPO/main")
SRCS=()
for f in "$CORE"/src/*.cpp; do [[ "$(basename "$f")" == prph_run.cpp ]] || SRCS+=("$f"); done

grep -q 'if (!(u < kGaussMaxU)) return 0.0f;' "$CORE/src/effects.cpp" || { echo "gauss() changed: update this script" >&2; exit 1; }
sed 's/if (!(u < kGaussMaxU)) return 0.0f;/return std::exp(-0.5f * u);/' "$CORE/src/effects.cpp" > "$TMP/effects_exact.cpp"
EXACT=()
for f in "${SRCS[@]}"; do [[ "$(basename "$f")" == effects.cpp ]] && EXACT+=("$TMP/effects_exact.cpp") || EXACT+=("$f"); done

g++ "${FLAGS[@]}" -w "${EXACT[@]}" "$REPO/tools/render_check_ref.cpp" -o "$TMP/ref_exact"
g++ "${FLAGS[@]}" -w "${SRCS[@]}" "$REPO/tools/render_check_ref.cpp" -o "$TMP/ref_table"
"$TMP/ref_exact" "$COMMIT" > "$REPO/main/render_check_ref.h"
"$TMP/ref_exact" > "$TMP/exact.bin"
"$TMP/ref_table" > "$TMP/table.bin"
python3 - "$TMP/exact.bin" "$TMP/table.bin" <<'EOF'
import struct, sys
a = struct.unpack("864f", open(sys.argv[1], "rb").read())
b = struct.unpack("864f", open(sys.argv[2], "rb").read())
d = [abs(x - y) for x, y in zip(a, b)]
i = max(range(len(d)), key=d.__getitem__)
print(f"host: max |table - exact| {d[i]:.3e} at float {i} (pixel {i // 3}); mean rgb {sum(a) / len(a):.4f}; "
      f"lit floats {sum(1 for x in a if x > 0.01)} of {len(a)}")
EOF
echo "wrote main/render_check_ref.h (prph_core ${COMMIT:0:10})"
