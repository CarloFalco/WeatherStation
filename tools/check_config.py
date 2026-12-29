#!/usr/bin/env python3
"""Consistency of firmware/data/config.ini with config/parametri.yaml and the firmware pinout.

The compiled defaults are compared with config.ini by the native test test_config.
"""
from __future__ import annotations

import configparser
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent


def main() -> int:
    params = yaml.safe_load((ROOT / "config" / "parametri.yaml").read_text(encoding="utf-8"))
    ini = configparser.ConfigParser(inline_comment_prefixes=(";", "#"))
    ini.read(ROOT / "firmware" / "data" / "config.ini", encoding="utf-8")
    checks = [
        ("station.id", ini["station"]["id"], params["stazione"]["id"]),
        ("station.interval_s", ini.getint("station", "interval_s"), params["stazione"]["intervallo_s"]),
        ("sensors.rain_mm_per_pulse", ini.getfloat("sensors", "rain_mm_per_pulse"),
         params["pluviometro"]["mm_per_impulso"]),
        ("sensors.wind_mps_per_hz", ini.getfloat("sensors", "wind_mps_per_hz"), params["anemometro"]["mps_per_hz"]),
    ]
    # Pinout: spec 01 is the source of truth, pins.h must match it.
    spec = (ROOT / "docs" / "spec" / "01-elettronica.md").read_text(encoding="utf-8")
    table = spec.split("## Pinout stazione", 1)[1].split("\n## ", 1)[0]
    pins = dict(re.findall(r"constexpr int (\w+) = (\d+);",
                           (ROOT / "firmware" / "station" / "config" / "pins.h").read_text(encoding="utf-8")))
    rows = re.findall(r"^\| (\d+) \| (\w+) \|", table, flags=re.M)
    checks += [("pin " + name, pins.get(name), gpio) for gpio, name in rows]
    checks.append(("number of pins", len(pins), len(rows)))

    # Pins that must stay untouched: strapping (4 is allowed as an analog input, D-045), RGB LED (8: never high, it would feed the unpowered
    # CP2102N), USB, UART0.
    banned = {"5", "8", "9", "12", "13", "15", "16", "17"}
    checks.append(("reserved pins in pins.h", sorted(banned & set(pins.values())), []))
    # The version is sent in the frame: protocol::kVersionSize limits it to 14 characters.
    version = configparser.ConfigParser(interpolation=None, strict=False)
    version.read(ROOT / "firmware" / "platformio.ini", encoding="utf-8")
    fw = version["firmware"]["version"]
    checks.append(("firmware version '%s' valid" % fw, bool(re.fullmatch(r"[A-Za-z0-9._+-]{1,14}", fw)), True))

    ok = True
    for name, got, expected in checks:
        good = got == expected
        ok &= good
        if not good:
            print("  [FAIL] %s: firmware %r, expected %r" % (name, got, expected))
    print("config and pinout: %d checks, %s" % (len(checks), "OK" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
