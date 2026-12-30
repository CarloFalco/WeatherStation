"""Catena della fase 3: piazzamento, sbroglio, DRC, export, meccanica.yaml.

  build_pcb.py              riusa le piste salvate in sbroglio/ (serve che il DSN non sia cambiato)
  build_pcb.py --esporta    non tocca la scheda: solo DRC, export e meccanica.yaml
  build_pcb.py --sbroglia   rilancia Freerouting (variabile FREEROUTING_JAR, predefinito C:/tools/freerouting.jar)
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from kicad_env import CLI, HW, PROJ, ROOT

S, FAB, R = HW / "scripts", HW / "fab", HW / "sbroglio"
SCH, PCB, PRO = (HW / f"{PROJ}.kicad_{x}" for x in ("sch", "pcb", "pro"))
KPY = next((p for p in (ROOT / "bin/python.exe",) if p.exists()), "python3")
JAR = os.environ.get("FREEROUTING_JAR", "C:/tools/freerouting.jar")
PRIO = getattr(subprocess, "ABOVE_NORMAL_PRIORITY_CLASS", 0)      # a CPU satura kicad-cli resta fermo per minuti
TMP = Path(tempfile.mkdtemp())
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"


def run(*cmd, ok=(0,), timeout=180, tries=8, quiet=False):
    cmd = [str(c) for c in cmd]
    for i in range(tries):          # kicad-cli a volte si blocca (vedi README)
        try:
            r = subprocess.run(cmd, timeout=timeout, capture_output=quiet, text=True, creationflags=PRIO)
            break
        except subprocess.TimeoutExpired:
            print("timeout, riprovo:", *cmd[1:4], flush=True)
            for l in HW.glob("~*.lck"):
                l.unlink(missing_ok=True)
    else:
        sys.exit(f"FALLITO (timeout): {cmd}")
    if r.returncode not in ok:
        sys.exit(f"FALLITO ({r.returncode}): {cmd}\n{r.stderr or ''}")
    return r


def kpy(*args):
    """pcbnew riscrive il .kicad_pro: si ripristina quello generato, che contiene le regole."""
    pro = PRO.read_bytes()
    try:
        run(KPY, S / "gen_pcb.py", *args, timeout=600, tries=2)
    finally:
        PRO.write_bytes(pro)


def drc():
    rep = TMP / "drc.json"
    run(CLI, "pcb", "drc", "--schematic-parity", "--severity-all", "--format", "json", "-o", rep, PCB, quiet=True, timeout=60, tries=15)
    return json.loads(rep.read_text(encoding="utf8"))


FAB.mkdir(exist_ok=True); R.mkdir(exist_ok=True)
if "--esporta" not in sys.argv:
    net, dsn, ses = TMP / "net.xml", TMP / f"{PROJ}.dsn", R / f"{PROJ}.ses"
    run(CLI, "sch", "export", "netlist", "--format", "kicadxml", "-o", net, SCH, quiet=True)
    kpy("piazza", net, dsn)
    norm = re.sub(r"^\(pcb .*$", f"(pcb {PROJ}.dsn", dsn.read_text(encoding="utf8"), count=1, flags=re.M)
    dsn.write_text(norm, encoding="utf8", newline="\n")
    saved = R / f"{PROJ}.dsn"
    # valori dei componenti e disegni dei corpi non toccano le piste: esclusi dal confronto
    geo = lambda t: re.sub(r"\s+", " ", re.sub(r"\(outline \((?:path|polygon) [^()]*\)\)", "", re.sub(r' \(PN (?:"[^"]*"|[^)]*)\)', "", t)))
    if "--sbroglia" in sys.argv or not ses.exists():
        out = run("java", "-jar", JAR, "--gui.enabled=false", "-de", dsn, "-do", ses, "-mp", 100, "-mt", 1, "-da", timeout=900, tries=1, quiet=True).stdout
        print(*[l for l in out.splitlines() if "stage completed" in l], sep="\n")
        shutil.copy(dsn, saved)
    elif geo(saved.read_text(encoding="utf8")) != geo(norm):
        sys.exit("Il piazzamento o la netlist sono cambiati rispetto alle piste salvate: rilanciare con --sbroglia")
    kpy("sbroglia", ses)
    # pad GND con un solo raggio termico: si ruotano i raggi di 30 gradi e si ricontrolla, la regola non cambia
    pts = lambda d: sorted({f"{i['pos']['x']:.3f},{i['pos']['y']:.3f}" for v in d["violations"] if v["type"] == "starved_thermal"
                            for i in v["items"] if "Zone" not in i["description"]})
    for _ in range(4):
        if not (p := pts(drc())):
            break
        kpy("raggi", *p)
elif not PCB.exists():
    sys.exit("--esporta: manca il .kicad_pcb")

run(CLI, "pcb", "drc", "--schematic-parity", "--severity-all", "--exit-code-violations", "-o", FAB / "drc.rpt", PCB, timeout=60, tries=15)

run(KPY, S / "verifica_pcb.py")
run(KPY, S / "verifica_pcb.py", "--negativi", timeout=900)

G = TMP / "gerber"
G.mkdir()
run(CLI, "pcb", "export", "gerbers", "-o", f"{G}/", "-l", "F.Cu,B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts", "--subtract-soldermask", "--use-drill-file-origin", PCB, quiet=True)
run(CLI, "pcb", "export", "drill", "-o", f"{G}/", "--format", "excellon", "--excellon-units", "mm", "--excellon-separate-th", "--drill-origin", "plot", PCB, quiet=True)
zp = FAB / f"{PROJ}_gerber_jlcpcb.zip"
with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
    for f in sorted(G.iterdir()):
        if f.suffix != ".gbrjob":
            z.write(f, f.name)
run(sys.executable, S / "verifica_gerber.py", "--negativi", timeout=600)
pdf = ("pcb", "export", "pdf", "--mode-single", "--scale", "1", "--exclude-value")
run(CLI, *pdf, "-l", "F.Mask,F.SilkS,F.Fab,Edge.Cuts,Dwgs.User", "-o", FAB / f"{PROJ}_pcb_1a1_montaggio.pdf", PCB, quiet=True)
run(CLI, *pdf, "-l", "F.Cu,F.SilkS,Edge.Cuts,Dwgs.User", "-o", FAB / f"{PROJ}_pcb_1a1_fronte.pdf", PCB, quiet=True)
run(CLI, *pdf, "--mirror", "-l", "B.Cu,B.SilkS,Edge.Cuts", "-o", FAB / f"{PROJ}_pcb_1a1_retro_specchiato.pdf", PCB, quiet=True)
run(CLI, "pcb", "export", "step", "--force", "--drill-origin", "--subst-models", "-o", FAB / f"{PROJ}.step", PCB, timeout=900, tries=2, quiet=True)
run(KPY, S / "gen_meccanica.py")
for side, extra in (("top", ()), ("bottom", ()), ("iso", ("--rotate", "-45,0,30", "--perspective"))):
    run(CLI, "pcb", "render", "--side", "bottom" if side == "bottom" else "top", *extra, "-w", 1800, "--height", 1500, "--quality", "basic",
        "-o", FAB / f"{PROJ}_3d_{side}.png", PCB, timeout=900, tries=2, quiet=True)
print("OK: PCB completato")
