#!/usr/bin/env python3
"""Project checks: firmware builds, SYS-05, configuration, native tests, energy budget.

Each build is copied at once to dist/ (emptied before the first one) as <env>-firmware.bin and
<env>-firmware.factory.bin; a missing <env>-firmware.bin is a failure.
The LittleFS image with firmware/data/config.ini becomes dist/station-littlefs.bin, required as well.

Usage: python scripts/check.py [--skip-build]
With --skip-build the firmware is not built: SYS-05 is checked on the ELF files of the last build
and fails if they are missing.
Exit code != 0 if any step fails. Python 3.12, stdlib + pyyaml only.

Environment handling (Windows):
- pio is searched in PATH, then next to the running interpreter (venv Scripts/bin).
- if g++ is not in PATH and C:\\msys64\\ucrt64\\bin exists, it is added to the child PATH.
- MSYSTEM is removed from the child environment: when launched from Git Bash it makes the
  pioarduino installer (idf_tools.py) abort with "MSys/Mingw is not supported".
- a failed build is retried once (OneDrive may lock files); the retry is reported.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
BUILD_DIR = ROOT / ".pio" / "build"  # workspace_dir in platformio.ini
DIST = ROOT / "dist"
BUILD_ENVS = ["station", "station-release", "gateway"]
MSYS_BIN = Path(r"C:\msys64\ucrt64\bin")


def child_env() -> dict[str, str]:
    env = dict(os.environ)
    env.pop("MSYSTEM", None)
    env["PYTHONIOENCODING"] = "utf-8"
    if sys.platform == "win32" and not shutil.which("g++", path=env.get("PATH")) and MSYS_BIN.is_dir():
        env["PATH"] = str(MSYS_BIN) + os.pathsep + env.get("PATH", "")
    return env


def find_pio(env: dict[str, str]) -> str:
    found = shutil.which("pio", path=env.get("PATH"))
    if found:
        return found
    scripts = Path(sys.executable).parent
    for name in ("pio.exe", "pio"):
        if (scripts / name).exists():
            return str(scripts / name)
    raise SystemExit("pio not found: install platformio in the active Python environment")


def run(label: str, cmd: list[str], cwd: Path, env: dict[str, str], retries: int = 0) -> tuple[bool, float, int]:
    """Run a step; returns (ok, seconds, attempts). Output is streamed."""
    print("\n" + "=" * 70 + "\n== %s\n== %s\n" % (label, " ".join(cmd)) + "=" * 70, flush=True)
    start = time.time()
    attempts = 0
    while True:
        attempts += 1
        rc = subprocess.run(cmd, cwd=cwd, env=env).returncode
        if rc == 0:
            return True, time.time() - start, attempts
        if attempts > retries:
            return False, time.time() - start, attempts
        print("-- step failed (rc=%d), retrying once (possible OneDrive file lock)" % rc, flush=True)
        time.sleep(5)


def collect(env_name: str) -> bool:
    """Copy the binaries of one environment to dist/; False if firmware.bin is missing or empty."""
    DIST.mkdir(exist_ok=True)
    for name in ("firmware.bin", "firmware.factory.bin"):
        src = BUILD_DIR / env_name / name
        if src.is_file():
            shutil.copy2(src, DIST / ("%s-%s" % (env_name, name)))
    out = DIST / (env_name + "-firmware.bin")
    ok = out.is_file() and out.stat().st_size > 0
    if not ok:
        print("-- missing binary: %s" % out, flush=True)
    return ok


def collect_filesystem() -> bool:
    """Copy the LittleFS image (data/config.ini) to dist/; without it the station does not transmit."""
    src = BUILD_DIR / "station" / "littlefs.bin"
    out = DIST / "station-littlefs.bin"
    if not src.is_file() or src.stat().st_size == 0:
        print("-- missing file system image: %s" % src, flush=True)
        return False
    if (FIRMWARE / "data" / "config.ini").read_bytes().splitlines()[0] not in src.read_bytes():
        print("-- config.ini is not in the file system image", flush=True)
        return False
    DIST.mkdir(exist_ok=True)
    shutil.copy2(src, out)
    return True


def main() -> int:
    skip_build = "--skip-build" in sys.argv
    env = child_env()
    pio = find_pio(env)
    results: list[tuple[str, bool, float, int]] = []

    if not skip_build:
        if DIST.is_dir():
            shutil.rmtree(DIST)
        for e in BUILD_ENVS:
            ok, secs, tries = run("build " + e, [pio, "run", "-e", e], FIRMWARE, env, retries=1)
            results.append(("build " + e, ok, secs, tries))
            results.append(("dist/%s-firmware.bin" % e, ok and collect(e), 0.0, 1))
            if e == "station":
                ok, secs, tries = run("station file system image", [pio, "run", "-e", e, "-t", "buildfs"], FIRMWARE,
                                      env, retries=1)
                results.append(("dist/station-littlefs.bin", ok and collect_filesystem(), secs, tries))
    ok, secs, tries = run("SYS-05: no WiFi/BLE/Zigbee/OTA on the station",
                          [sys.executable, str(ROOT / "tools" / "check_no_radio.py")], ROOT, env)
    results.append(("check_no_radio.py", ok, secs, tries))
    ok, secs, tries = run("configuration and pinout", [sys.executable, str(ROOT / "tools" / "check_config.py")],
                          ROOT, env)
    results.append(("check_config.py", ok, secs, tries))
    ok, secs, tries = run("test native", [pio, "test", "-e", "native"], FIRMWARE, env, retries=1)
    results.append(("pio test -e native", ok, secs, tries))
    ok, secs, tries = run("energy budget tests",
                          [sys.executable, str(ROOT / "tools" / "test_energy_budget.py")], ROOT, env)
    results.append(("test_energy_budget.py", ok, secs, tries))
    ok, secs, tries = run("energy budget", [sys.executable, str(ROOT / "tools" / "energy_budget.py")], ROOT, env)
    results.append(("energy_budget.py", ok, secs, tries))

    print("\n" + "=" * 70 + "\nSUMMARY")
    for name, ok, secs, tries in results:
        print("  %-34s %-5s %7.1fs%s" % (name, "OK" if ok else "FAIL", secs,
                                         "  (retried)" if tries > 1 else ""))
    failed = [n for n, ok, _, _ in results if not ok]
    print("RESULT: %s" % ("GREEN" if not failed else "RED (" + ", ".join(failed) + ")"))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
