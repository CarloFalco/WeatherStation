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
for f in getall(pcb, "footprint"):
    at = [float(v) for v in get(f, "at")[1:]]
    a = math.radians(at[2] if len(at) > 2 else 0)
    for p in getall(f, "pad"):
        x, y = map(float, get(p, "at")[1:3])
        X, Y = at[0] + x * math.cos(a) + y * math.sin(a), at[1] - x * math.sin(a) + y * math.cos(a)
        exp["NPTH" if p[2] == "np_thru_hole" else "PTH"][(round(X - ax, 2), round(ay - Y, 2), float(get(p, "drill")[1]))] += 1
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
print(f"contorno {size[0]} x {size[1]} mm chiuso, errori {len(errors)}")
for e in errors:
    print("ERRORE:", e)
sys.exit(bool(errors))
