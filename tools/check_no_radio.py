#!/usr/bin/env python3
"""SYS-05: the station must not use WiFi, BLE, Zigbee/802.15.4 nor OTA.

Checks, on the station only (the gateway legitimately uses WiFi):
1. sources (firmware/station, firmware/lib): no include, class or API of those stacks;
2. partition table: one factory app, no otadata and no ota_N slot;
3. linked ELF files: no code of those stacks among the symbols (ROM symbols excluded).

Limits, which only a measurement on the hardware can cover:
- the check is static and based on names: it proves that the start functions of the stacks are not
  in the binary, not what the silicon does;
- the ESP32-C6 mask ROM always contains WiFi/BLE code and its symbols appear in the ELF as absolute
  ('A') addresses: they are ignored, because without the drivers in flash nothing can start them;
- btMemRelease(), called by the Arduino core at boot, is allowed: it frees the memory reserved for
  Bluetooth and does not start it. Reading the partition state (esp_ota_get_*) is allowed for the
  same reason: only writing an update is forbidden.
- the precompiled ESP-IDF libraries link and initialise the radio coexistence arbiter (coex_*) by
  themselves; it is only bookkeeping and does not power any radio.

Usage: python tools/check_no_radio.py
Exit code 1 if anything is found or if a requested ELF is missing.
"""
from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
STATION_ENVS = ["station", "station-release"]
SOURCE_DIRS = [FIRMWARE / "station", FIRMWARE / "lib"]
SOURCE_SUFFIXES = {".c", ".cc", ".cpp", ".h", ".hpp", ".ino", ".s"}

SOURCE_PATTERNS = [
    (r"#\s*include\s*[<\"][^>\"]*(wifi|esp_now|bluetooth|bluedroid|nimble|\bble|esp_bt|esp_gatt|esp_gap|"
     r"ieee802154|zigbee|openthread|\bota\b|esp_ota|https_ota|httpupdate|update\.h|network\.h|esp_netif|"
     r"webserver|espmdns|esp_phy|esp_coex|httpclient|networkclient)", "include"),
    (r"\bWiFi\w*\s*[.(]|\besp_wifi_\w+|\besp_now_\w+|\besp_netif_\w+|\besp_phy_\w+|\bHTTPClient\b", "WiFi API"),
    (r"\bBLE\w+\s*[:(]|\bBluetooth\w*|\besp_ble\w*|\besp_bt_\w+|\bnimble_\w+|\bbtStart\b", "Bluetooth API"),
    (r"\bZigbee\w*|\besp_zb_\w+|\besp_ieee802154_\w+|\botInstance\w*", "802.15.4 API"),
    (r"\bArduinoOTA\b|\besp_ota_\w+|\besp_https_ota\w*|\bUpdate\s*\.|\bHTTPUpdate\b", "OTA API"),
]

# Functions without which each stack cannot start or an update cannot be written.
SYMBOL_PATTERNS = [
    (r"^(esp_wifi_(init|start|connect|set_mode)\w*|wifi_(init|start)\w*|ieee80211_\w+|esp_now_init|"
     r"esp_supplicant_init|_ZN\w*WiFi\w*|WiFi)$", "WiFi"),
    (r"^(esp_netif_init|esp_netif_new|tcpip_init|lwip_socket|esp_phy_\w+|register_chipv7_phy|_ZN\w*(HTTPClient|NetworkClient)\w*)$", "network/PHY"),
    (r"^(esp_bt_controller_(init|enable)|esp_bluedroid_(init|enable)|esp_ble_\w+|nimble_port_init|ble_hs_\w+|"
     r"r_ble_\w+|btStart|_ZN\w*(BLE|Bluetooth)\w+)$", "Bluetooth"),
    (r"^(esp_ieee802154_\w+|ieee802154_\w+|esp_zb_\w+|zb_\w+|otInstance\w*|esp_openthread_\w+)$", "802.15.4"),
    (r"^(esp_ota_(begin|write\w*|end|set_boot_partition)|esp_https_ota\w*|_ZN\w*(ArduinoOTA|UpdateClass|HTTPUpdate)\w*)$",
     "OTA"),
]


def strip_comments(text: str) -> str:
    """Blank comments, keeping the line numbers."""
    text = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def check_sources() -> list[str]:
    found = []
    files = [p for d in SOURCE_DIRS for p in sorted(d.rglob("*")) if p.suffix.lower() in SOURCE_SUFFIXES]
    if not files:
        return ["no station source found: wrong path?"]
    for path in files:
        for number, line in enumerate(strip_comments(path.read_text(encoding="utf-8")).splitlines(), 1):
            for pattern, what in SOURCE_PATTERNS:
                flags = re.I if what == "include" else 0
                if re.search(pattern, line, flags):
                    found.append("%s:%d: %s: %s" % (path.relative_to(ROOT), number, what, line.strip()))
    print("sources: %d files scanned" % len(files))
    return found


def check_partitions() -> list[str]:
    path = FIRMWARE / "station" / "partitions.csv"
    rows = [[c.strip() for c in line.split(",")] for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.strip().startswith("#")]
    apps = [r for r in rows if r[1] == "app"]
    found = ["partitions: OTA entry '%s'" % r[0] for r in rows if "ota" in r[2].lower()]
    if len(apps) != 1 or apps[0][2] != "factory":
        found.append("partitions: exactly one factory app expected, got %d app entries" % len(apps))
    ini = (FIRMWARE / "platformio.ini").read_text(encoding="utf-8")
    station = ini.split("[env:station]", 1)[1].split("\n[", 1)[0]
    if "board_build.partitions = station/partitions.csv" not in station:
        found.append("platformio.ini: [env:station] does not use station/partitions.csv")
    print("partitions: %s" % ", ".join("%s(%s)" % (r[0], r[2]) for r in rows))
    return found


def find_nm() -> str:
    core = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
    hits = sorted(core.glob("packages/toolchain-riscv32-esp*/bin/riscv32-esp-elf-nm*"))
    if not hits:
        raise SystemExit("riscv32-esp-elf-nm not found in %s" % core)
    return str(hits[0])


def check_elf(env: str, nm: str) -> list[str]:
    elf = ROOT / ".pio" / "build" / env / "firmware.elf"
    if not elf.is_file():
        return ["%s: missing %s (build it first)" % (env, elf)]
    out = subprocess.run([nm, "--defined-only", str(elf)], capture_output=True, text=True, check=True).stdout
    names = [(p[1], p[2]) for p in (line.split(None, 2) for line in out.splitlines()) if len(p) == 3]
    linked = [n for kind, n in names if kind not in "Aa"]
    if "app_main" not in linked or len(linked) < 1000:
        return ["%s: the symbol table looks incomplete, check not reliable" % env]
    found = ["%s: %s symbol %s" % (env, what, n) for n in linked for pattern, what in SYMBOL_PATTERNS
             if re.match(pattern, n)]
    print("%s: %d linked symbols scanned, %d ROM/absolute ignored" % (env, len(linked), len(names) - len(linked)))
    return found


def main() -> int:
    found = check_sources() + check_partitions()
    nm = find_nm()
    for env in STATION_ENVS:
        found += check_elf(env, nm)
    for f in found:
        print("  [FAIL] " + f)
    print("SYS-05: %s" % ("OK" if not found else "FAILED (%d findings)" % len(found)))
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
