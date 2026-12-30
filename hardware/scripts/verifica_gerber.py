"""Rilegge i gerber e i drill dallo zip per JLCPCB e li confronta con la scheda KiCad."""
import re
import sys
import zipfile
from collections import Counter
from kicad_env import HW, PROJ
from sexp import parse, get, getall

errors = []
chk = lambda ok, m: errors.append(m) if not ok else None
z = zipfile.ZipFile(HW / f"fab/{PROJ}_gerber_jlcpcb.zip")
names = z.namelist()
want = ["F_Cu.gtl", "B_Cu.gbl", "F_Mask.gts", "B_Mask.gbs", "F_Silkscreen.gto", "B_Silkscreen.gbo", "Edge_Cuts.gm1", "PTH.drl", "NPTH.drl"]
for w in want:
    chk(any(n.endswith("-" + w) for n in names), f"manca {w}")
chk(len(names) == len(want), f"file nello zip: {names}")
rd = lambda suf: z.read(next(n for n in names if n.endswith("-" + suf))).decode()

# contorno: un solo percorso chiuso
g = rd("Edge_Cuts.gm1")
chk("%MOMM*%" in g and "%FSLAX46Y46*%" in g, "contorno: formato inatteso")
segs, cur = [], None
for x, y, d in re.findall(r"X(-?\d+)Y(-?\d+)D0([12])\*", g):
    p = (int(x) / 1e6, int(y) / 1e6)
    if d == "1":
        segs.append((cur, p))
    cur = p
ends = Counter(p for s in segs for p in s)
xs, ys = [p[0] for p in ends], [p[1] for p in ends]
size = (round(max(xs) - min(xs), 3), round(max(ys) - min(ys), 3))
chk(len(segs) == 4 and all(c == 2 for c in ends.values()), f"contorno non chiuso: {segs}")
pcb = parse((HW / f"{PROJ}.kicad_pcb").read_text(encoding="utf8"))
edge = next(r for r in getall(pcb, "gr_rect") if get(r, "layer")[1] == "Edge.Cuts")
W, H = (round(abs(float(get(edge, "end")[i]) - float(get(edge, "start")[i])), 3) for i in (1, 2))
chk(size == (W, H), f"dimensioni {size}, attese {(W, H)}")

# strati non vuoti
for s in want[:7]:
    n = len(re.findall(r"D0[13]\*", rd(s)))
    print(f"  {s:20s} {n:6d} operazioni")
    chk(n > 0, f"{s} vuoto")

# fori: posizione e diametro uguali a quelli della scheda
def drill(s):
    tools = {t: float(d) for t, d in re.findall(r"^T(\d+)C([\d.]+)", s, re.M)}
    out, t = Counter(), None
    for ln in s.split("%", 1)[1].splitlines():
        if m := re.fullmatch(r"T(\d+)", ln):
            t = m.group(1)
        elif m := re.fullmatch(r"X(-?[\d.]+)Y(-?[\d.]+)", ln):
            out[(round(float(m.group(1)), 2), round(float(m.group(2)), 2), tools[t])] += 1
    chk("METRIC" in s and "G85" not in s, "drill: unita' o asole inattese")
    return out


import math
ax, ay = map(float, get(get(pcb, "setup"), "aux_axis_origin")[1:3])
exp = {"PTH": Counter(), "NPTH": Counter()}
pads = []
ref = lambda f: next(p[2] for p in getall(f, "property") if p[1] == "Reference")
for f in getall(pcb, "footprint"):
    at = [float(v) for v in get(f, "at")[1:]]
    a = math.radians(at[2] if len(at) > 2 else 0)
    for p in getall(f, "pad"):
        if p[2] == "smd" and "F.Cu" not in get(p, "layers"):
            errors.append(f"{ref(f)}.{p[1]}: piazzola SMD non sullo strato superiore")
        x, y = map(float, get(p, "at")[1:3])
        X, Y = at[0] + x * math.cos(a) + y * math.sin(a), at[1] - x * math.sin(a) + y * math.cos(a)
        if p[2] != "smd":
            exp["NPTH" if p[2] == "np_thru_hole" else "PTH"][(round(X - ax, 2), round(ay - Y, 2), float(get(p, "drill")[1]))] += 1
        if p[2] != "np_thru_hole" and p[1]:
            n = get(p, "net")
            strati = "FB" if p[2] == "thru_hole" else "F"
            pads.append((f"{ref(f)}.{p[1]}", n[-1] if n else f"libera {ref(f)}.{p[1]}", X - ax, ay - Y, strati))
for v in getall(pcb, "via"):
    x, y = map(float, get(v, "at")[1:3])
    exp["PTH"][(round(x - ax, 2), round(ay - y, 2), float(get(v, "drill")[1]))] += 1
for k in exp:
    got = drill(rd(k + ".drl"))
    near = lambda a, b: abs(a[0] - b[0]) < .02 and abs(a[1] - b[1]) < .02 and abs(a[2] - b[2]) < .006
    miss = [e for e in exp[k] if not any(near(e, q) for q in got)]
    print(f"  {k}: {sum(got.values())} fori, diametri {sorted({q[2] for q in got})}")
    chk(sum(got.values()) == sum(exp[k].values()) and not miss, f"{k}: attesi {sum(exp[k].values())}, trovati {sum(got.values())}, fuori posto {miss[:5]}")
    chk(min(q[2] for q in got) >= 0.3 and max(q[2] for q in got) <= 6.3, f"{k}: diametro fuori limite")
    chk(all(0 < q[0] < W and 0 < q[1] < H for q in got), f"{k}: fori fuori dalla scheda")
from gerber_reti import confronta
pth = [(x, y) for (x, y, _), n in drill(rd("PTH.drl")).items()]


def reti(f, b, t=""):
    e, n = confronta(f, b, pth, pads, W, H)
    if not t:
        print(f"  reti ricostruite dal rame: {len({p[1] for p in pads})} attese, {n} trovate, {len(pads)} piazzole")
        errors.extend(e)
    return e


gf, gb = rd("F_Cu.gtl"), rd("B_Cu.gbl")
reti(gf, gb)
if "--negativi" in sys.argv:                        # un corto e un'interruzione aggiunti ai gerber: devono essere trovati
    a = next(p for p in pads if p[0] == "J10.2"); c = next(p for p in pads if p[0] == "J10.1")
    ap = re.search(r"%ADD(\d+)C,0\.[3-9]\d*\*%", gf).group(1)
    xy = lambda p: f"X{round(p[2] * 1e6)}Y{round(p[3] * 1e6)}"
    corto = gf.replace("M02*", f"D{ap}*\n{xy(a)}D02*\n{xy(c)}D01*\nM02*")
    w4 = re.search(r"%ADD(\d+)C,0\.400000\*%", gb).group(1)
    cur, righe = None, []
    for ln in gb.splitlines():                       # via tutte le piste disegnate con quell'apertura
        if m := re.fullmatch(r"D(\d+)\*", ln):
            cur = m.group(1)
        righe.append(ln.replace("D01*", "D02*") if cur == w4 and ln.startswith(("X", "Y")) else ln)
    taglio = "\n".join(righe)
    for nome, e, k in (("corto BAT_P-BAT_N", reti(corto, gb, "x"), "corto"), ("piste da 0,4 mm tolte dal retro", reti(gf, taglio, "x"), "interrotta")):
        t = any(k in m for m in e)
        print(f"  prova negativa: {nome}: {'trovato' if t else 'NON TROVATO'}")
        chk(t, f"prova negativa non trovata: {nome}")
print(f"contorno {size[0]} x {size[1]} mm chiuso, errori {len(errors)}")
for e in errors:
    print("ERRORE:", e)
sys.exit(bool(errors))
