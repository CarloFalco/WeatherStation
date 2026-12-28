#!/usr/bin/env python3
"""Project checks: firmware builds, native tests, energy budget.

Usage: python scripts/check.py [--skip-build]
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


def main() -> int:
    skip_build = "--skip-build" in sys.argv
    env = child_env()
    pio = find_pio(env)
    results: list[tuple[str, bool, float, int]] = []

    if not skip_build:
        for e in BUILD_ENVS:
            ok, secs, tries = run("build " + e, [pio, "run", "-e", e], FIRMWARE, env, retries=1)
            results.append(("build " + e, ok, secs, tries))
    ok, secs, tries = run("test native", [pio, "test", "-e", "native"], FIRMWARE, env, retries=1)
    results.append(("pio test -e native", ok, secs, tries))
    ok, secs, tries = run("energy budget", [sys.executable, str(ROOT / "tools" / "energy_budget.py")], ROOT, env)
    results.append(("energy_budget.py", ok, secs, tries))

    print("\n" + "=" * 70 + "\nSUMMARY")
    for name, ok, secs, tries in results:
        print("  %-24s %-5s %7.1fs%s" % (name, "OK" if ok else "FAIL", secs,
                                         "  (retried)" if tries > 1 else ""))
    failed = [n for n, ok, _, _ in results if not ok]
    print("RESULT: %s" % ("GREEN" if not failed else "RED (" + ", ".join(failed) + ")"))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
