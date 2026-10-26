"""Does the ESP32 (Xtensa LX6) toolchain emit fused multiply-add? Run with the system python from PowerShell:

    C:\\Users\\athankachan\\AppData\\Local\\Programs\\Python\\Python312\\python.exe tools\\fma_probe.py

1. Compiles `a*b + c`, `c - a*b` and an axpy loop with xtensa-esp32-elf-g++ under several flag sets and counts
   madd.s / msub.s in the disassembly.
2. Counts madd.s / msub.s in this project's own objects (main, prph_core) in build/, which must be zero
   (they compile with -ffp-contract=off), and lists the functions of the linked ELF that contain them
   (precompiled libraries: newlib's libm, lwIP, ...). Run tools/build.py first for part 2.
"""

from __future__ import annotations

import re
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build import DEFAULT_IDF, REPO, idf_env  # noqa: E402

SNIPPET = """\
extern "C" float fma_probe(float a, float b, float c) { return a * b + c; }
extern "C" float fms_probe(float a, float b, float c) { return c - a * b; }
extern "C" void axpy(float* y, const float* x, float a, int n) { for (int i = 0; i < n; ++i) y[i] = a * x[i] + y[i]; }
"""
FLAGS = ["-O2", "-O2 -ffp-contract=off", "-O2 -mno-fused-madd", "-O2 -ffp-contract=fast", "-Os"]
FUSED = re.compile(r"\s(madd|msub)\.s\s")


def tool(env: dict[str, str], name: str) -> str:
    for d in env["PATH"].split(";"):
        p = Path(d) / f"{name}.exe"
        if p.exists():
            return str(p)
    sys.exit(f"{name} not found on the IDF PATH")


def main() -> int:
    env = idf_env(DEFAULT_IDF)
    gxx, objdump = tool(env, "xtensa-esp32-elf-g++"), tool(env, "xtensa-esp32-elf-objdump")
    print(subprocess.run([gxx, "--version"], capture_output=True, text=True, env=env).stdout.splitlines()[0])
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "fma.cpp"
        src.write_text(SNIPPET)
        for flags in FLAGS:
            obj = Path(td) / "fma.o"
            r = subprocess.run([gxx, "-c", "-mlongcalls", *flags.split(), str(src), "-o", str(obj)],
                               capture_output=True, text=True, env=env)
            note = " (warns: " + r.stderr.strip().splitlines()[-1].split("warning: ")[-1] + ")" if r.stderr.strip() else ""
            dis = subprocess.run([objdump, "-d", str(obj)], capture_output=True, text=True, env=env).stdout
            print(f"  {flags:28s} madd.s/msub.s: {len(FUSED.findall(dis))}{note}")

    build = REPO / "build"
    objs = sorted(p for d in ("esp-idf/main", "esp-idf/prph_core") for p in (build / d).rglob("*.obj"))
    if not objs:
        print("no build/ objects: run tools/build.py first")
        return 0
    own = 0
    for o in objs:
        n = len(FUSED.findall(subprocess.run([objdump, "-d", str(o)], capture_output=True, text=True, env=env).stdout))
        own += n
        if n:
            print(f"  FUSED in {o.relative_to(build)}: {n}")
    print(f"project objects (main + prph_core): {len(objs)} files, {own} madd.s/msub.s")
    dis = subprocess.run([objdump, "-d", str(build / "lt_sh.elf")], capture_output=True, text=True, env=env).stdout
    by_fn: Counter[str] = Counter()
    fn = "?"
    for line in dis.splitlines():
        m = re.match(r"^[0-9a-f]+ <(.+)>:$", line)
        if m:
            fn = m.group(1)
        elif FUSED.search(line):
            by_fn[fn] += 1
    print(f"linked ELF: {sum(by_fn.values())} madd.s/msub.s in {len(by_fn)} functions; most:")
    for name, n in by_fn.most_common(8):
        print(f"  {n:3d}  {name}")
    print("(single hits in integer code are data bytes between functions decoded as instructions)")
    return 1 if own else 0


if __name__ == "__main__":
    sys.exit(main())
