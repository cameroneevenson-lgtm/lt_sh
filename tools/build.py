"""Build lt_sh locally with ESP-IDF (no CI). Run with the SYSTEM python from PowerShell or cmd:

    C:\\Users\\athankachan\\AppData\\Local\\Programs\\Python\\Python312\\python.exe tools\\build.py
    ... tools\\build.py --clean              # delete the build dir first
    ... tools\\build.py --no-spike           # without the G1b benchmarks (CONFIG_PRPH_SPIKE=n)
    ... tools\\build.py --never-valid        # the deliberately broken OTA test build (never marks itself valid)
    ... tools\\build.py --ddp                # the DDP receiver (desk) build: CONFIG_PRPH_DDP=y, no show
    ... tools\\build.py --hybrid             # ddp + the on-device show behind an arbiter and the GPIO 17 button
    ... tools\\build.py --home              # hybrid for the home unit: dark at power-up, button steps the gain, 2.7 A

It applies `idf_tools.py export --format key-value` to a copy of this environment (the IDF tool paths, the IDF
python venv), then runs `idf.py build` and `idf.py merge-bin` with the venv's python. Nothing is flashed.
Outputs, in dist/:
    lt_sh_<ver>_merged.bin   bootloader + partition table + otadata + app, for `esptool write_flash 0x0`
    lt_sh_<ver>.bin          the app alone, for `POST /ota`
and the app size against the smallest OTA slot. idf_tools.py refuses Git Bash / MSYS, so this does too.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
IDF_VERSION = "5.5.6"  # also enforced by CMakeLists.txt
DEFAULT_IDF = Path(os.environ.get("LT_SH_IDF_PATH", r"C:\Users\athankachan\esp\v5.5.6\esp-idf"))
VARIANTS = {  # name -> (build dir, extra sdkconfig defaults file(s), ";"-separated, applied in order)
    "spike": ("build", None),
    "nospike": ("build_nospike", "sdkconfig.nospike"),
    "never_valid": ("build_never_valid", "sdkconfig.never_valid"),
    "ddp": ("build_ddp", "sdkconfig.ddp"),
    "hybrid": ("build_hybrid", "sdkconfig.hybrid"),
    "home": ("build_home", "sdkconfig.hybrid;sdkconfig.home"),
}


def idf_env(idf: Path) -> dict[str, str]:
    env = dict(os.environ)
    env["IDF_PATH"] = str(idf)
    out = subprocess.run(
        [sys.executable, str(idf / "tools" / "idf_tools.py"), "export", "--format", "key-value"],
        env=env, check=True, capture_output=True, text=True,
    ).stdout
    for line in out.splitlines():
        if "=" not in line:
            continue
        k, v = line.split("=", 1)
        env[k.strip()] = v.strip().replace("%PATH%", os.environ.get("PATH", ""))
    if "IDF_PYTHON_ENV_PATH" not in env:
        sys.exit("idf_tools.py export gave no IDF_PYTHON_ENV_PATH: is the IDF installed (install.bat)?")
    return env


def run(cmd: list[str], env: dict[str, str]) -> float:
    print(">", " ".join(cmd), flush=True)
    t0 = time.perf_counter()
    subprocess.run(cmd, env=env, check=True, cwd=REPO)
    return time.perf_counter() - t0


def ota_slot_bytes() -> int:
    sizes = []
    with open(REPO / "partitions.csv", newline="") as f:
        for row in csv.reader(line for line in f if line.strip() and not line.lstrip().startswith("#")):
            name, ptype, subtype = (c.strip() for c in row[:3])
            if ptype == "app":
                sizes.append(int(row[4].strip(), 0))
    return min(sizes)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--no-spike", action="store_true", help="build without CONFIG_PRPH_SPIKE (no benchmarks)")
    g.add_argument("--never-valid", action="store_true", help="the OTA rollback test build")
    g.add_argument("--ddp", action="store_true", help="the DDP receiver (desk) build, CONFIG_PRPH_DDP=y")
    g.add_argument("--hybrid", action="store_true", help="the DDP receiver + on-device show + button, CONFIG_PRPH_HYBRID=y")
    g.add_argument("--home", action="store_true", help="hybrid for the home unit (CONFIG_PRPH_HOME=y): dark at power-up, 2.7 A")
    ap.add_argument("--clean", action="store_true", help="delete the variant's build dir first")
    ap.add_argument("--idf", type=Path, default=DEFAULT_IDF, help="ESP-IDF checkout (default %(default)s)")
    a = ap.parse_args()

    if os.environ.get("MSYSTEM"):
        sys.exit("run this from PowerShell or cmd: idf_tools.py refuses Git Bash / MSYS (MSYSTEM is set)")
    variant = "nospike" if a.no_spike else "never_valid" if a.never_valid else "ddp" if a.ddp else "hybrid" if a.hybrid else "home" if a.home else "spike"
    bdir_name, extra = VARIANTS[variant]
    bdir = REPO / bdir_name
    if a.clean and bdir.exists():
        shutil.rmtree(bdir)

    env = idf_env(a.idf)
    py = str(Path(env["IDF_PYTHON_ENV_PATH"]) / "Scripts" / "python.exe")
    idf_py = str(a.idf / "tools" / "idf.py")
    defaults = "sdkconfig.defaults" + (f";{extra}" if extra else "")
    base = [py, idf_py, "-C", str(REPO), "-B", str(bdir),
            "-D", f"SDKCONFIG={bdir / 'sdkconfig'}", "-D", f"SDKCONFIG_DEFAULTS={defaults}"]

    # The app version (the lt_sh commit) is read when CMake configures, which an incremental build skips: an
    # existing build dir is reconfigured first so the image and its dist/ name carry the current commit.
    t_build = run([*base, "reconfigure"], env) if (bdir / "CMakeCache.txt").exists() else 0.0
    t_build += run([*base, "build"], env)
    desc = json.loads((bdir / "project_description.json").read_text())
    app_bin = bdir / desc["app_bin"]
    t_merge = run([*base, "merge-bin", "-o", "merged.bin"], env)
    run([*base, "size"], env)  # static DRAM/IRAM/flash use

    ver = desc.get("project_version", "unknown")
    ver = re.sub(r"[^A-Za-z0-9._-]", "_", ver)
    suffix = "" if variant == "spike" else f"_{variant}"
    dist = REPO / "dist"
    dist.mkdir(exist_ok=True)
    out_app = dist / f"lt_sh_{ver}{suffix}.bin"
    out_merged = dist / f"lt_sh_{ver}{suffix}_merged.bin"
    shutil.copyfile(app_bin, out_app)
    shutil.copyfile(bdir / "merged.bin", out_merged)

    size = app_bin.stat().st_size
    slot = ota_slot_bytes()
    print()
    print(f"variant:      {variant} (IDF {IDF_VERSION}, build dir {bdir.name})")
    print(f"version:      {desc.get('project_version')}")
    print(f"app image:    {out_app.relative_to(REPO)}  {size:,} B (0x{size:X})")
    print(f"merged image: {out_merged.relative_to(REPO)}  {out_merged.stat().st_size:,} B  (write_flash 0x0)")
    print(f"OTA slot:     {slot:,} B (0x{slot:X}); free {slot - size:,} B ({100 * (slot - size) / slot:.1f} %)")
    print(f"times:        build {t_build:.1f} s, merge-bin {t_merge:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
