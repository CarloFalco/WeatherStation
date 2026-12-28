"""Catena completa della fase 1: librerie, schema, ERC, verifica netlist, PDF, BOM."""
import subprocess
import sys
from kicad_env import CLI, HW, PROJ

S = HW / "scripts"
SCH = HW / f"{PROJ}.kicad_sch"
FAB = HW / "fab"
LOCK = HW / f"~{PROJ}.kicad_pro.lck"
FAB.mkdir(exist_ok=True)
FIELDS = "Reference,Value,Footprint,MPN,Datasheet,Nota,Da_confermare,${QUANTITY},${DNP}"
STEPS = [
    [sys.executable, S / "gen_librerie.py"],
    [sys.executable, S / "gen_schema.py"],
    [CLI, "sch", "erc", "--severity-all", "--exit-code-violations", "-o", FAB / "erc.rpt", SCH],
    [sys.executable, S / "verifica_netlist.py"],
    [CLI, "sch", "export", "pdf", "-o", FAB / f"{PROJ}_schema.pdf", SCH],
    [CLI, "sch", "export", "bom", "--fields", FIELDS, "--labels", "Rif,Valore,Footprint,Codice,Datasheet,Nota,Da confermare,Qta,Non montare",
     "--group-by", "Value,Footprint,MPN,${DNP}", "--ref-range-delimiter", "", "-o", FAB / f"{PROJ}_bom.csv", SCH],
]
for cmd in STEPS:
    # "sch erc" a volte si blocca, a prescindere dai file (causa non individuata): si riprova
    for prova in range(1, 21):
        try:
            rc = subprocess.run([str(c) for c in cmd], timeout=150 if cmd[0] == CLI else 400).returncode
            break
        except subprocess.TimeoutExpired:
            print(f"timeout, tentativo {prova}: {cmd[1:3]}", flush=True)
            LOCK.unlink(missing_ok=True)   # lasciato dal processo appena terminato
            rc = "timeout"
    if rc:
        sys.exit(f"FALLITO ({rc}): {cmd}")
print("OK: tutti i passi completati")
