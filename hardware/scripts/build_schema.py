"""Catena completa della fase 1: librerie, schema, ERC, verifica netlist, PDF, BOM."""
import csv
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
    [sys.executable, S / "simula_batteria.py"],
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
# Accessori che non sono simboli dello schema
EXTRA = [
    ("(U1)", "strip femmina 1x16", "passo 2,54, altezza 8,5 mm", "porta la DevKit", "", 2),
    ("(antenna)", "antenna 868 MHz 50 ohm con cavetto U.FL-SMA da pannello", "scelta aperta", "obbligatoria prima di accendere la radio; con R49 e J28 il cavetto e' SMA-SMA", "tipo di cavetto e di passaparete", 1),
    ("(J26)", "NTC 10k 2% B 3977 con connettore volante JST PH 2 poli", "Vishay NTCLE100E3103GB0; PHR-2 + 2 contatti SPH", "a contatto con la cella, fissata con nastro; senza NTC la carica resta bloccata", "curva dell'NTC acquistata", 1),
    ("(J10)", "connettore volante JST XH 2 poli", "XHP-2 + 2 contatti a crimpare serie SXH", "cavo batteria verso J10, AWG 22", "polarita' del cavo da misurare", 1),
    ("(batteria)", "fusibile 3 A con portafusibile in linea", "5x20 mm o lamellare", "obbligatorio: sul filo + della batteria, vicino alla cella", "3 A e' anche il limite di J10: proposto 2 A", 1),
    ("(JP1 JP2 JP3)", "cappuccio per ponticello", "passo 2,54", "JP4-JP9 sono aperti nella configurazione di default; 3 in piu' per JP5-JP7 se manca l'INA3221", "", 6),
    ("(J20)", "fili volanti", "4 fili da 0,5 mm2 o piu'", "dai pin POW, CH1, CH2, CH3 del modulo CJMCU-3221", "", 1),
]
with (FAB / f"{PROJ}_bom.csv").open("a", encoding="utf8", newline="") as f:
    w = csv.writer(f, quoting=csv.QUOTE_ALL, lineterminator="\n")
    for rif, val, cod, nota, dc, q in EXTRA:
        w.writerow([rif, val, "", cod, "", nota, dc, q, ""])
print("OK: tutti i passi completati")
