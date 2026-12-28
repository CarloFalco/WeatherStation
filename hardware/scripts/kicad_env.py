"""Percorsi di KiCad: variabile KICAD_ROOT oppure installazione utente/di sistema."""
import os
from pathlib import Path


def kicad_root():
    cands = [os.environ.get("KICAD_ROOT"),
             Path.home() / "AppData/Local/Programs/KiCad/10.0",
             "C:/Program Files/KiCad/10.0", "/usr"]
    for c in cands:
        if c and (Path(c) / "share/kicad/symbols/Device.kicad_sym").exists():
            return Path(c)
    raise SystemExit("KiCad 10 non trovato: impostare KICAD_ROOT")


ROOT = kicad_root()
SHARE = ROOT / "share/kicad"
CLI = next((p for p in (ROOT / "bin/kicad-cli.exe", ROOT / "bin/kicad-cli") if p.exists()), "kicad-cli")
HW = Path(__file__).resolve().parents[1]
PROJ = "weatherstation"
