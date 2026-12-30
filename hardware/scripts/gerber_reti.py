"""Ricostruisce le reti dai gerber di rame e dal file di foratura, senza usare gli attributi di rete scritti da KiCad.

Il rame si disegna a 40 punti per mm, si separano le zone contigue e si uniscono i due strati con i fori metallizzati.
"""
import math
import re
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

S = 40                                              # punti per mm: l'isolamento minimo (0,25 mm) vale 10 punti


def disegna(g, W, H):
    """Immagine booleana dello strato; origine del gerber in basso a sinistra della scheda."""
    img = Image.new("1", (int(W * S) + 1, int(H * S) + 1), 0)
    d = ImageDraw.Draw(img)
    X = lambda x, y: (x * S, (H - y) * S)
    macro = {m.group(1): m.group(2) for m in re.finditer(r"%AM(\w+)\*(.*?)%", g, re.S)}
    ap = {}
    for n, t, p in re.findall(r"%ADD(\d+)([A-Za-z_]\w*),?([^*]*)\*%", g):
        ap[n] = (t, [float(v) for v in p.split("X")] if p else [])

    def disco(x, y, r):
        a, b = X(x, y)
        d.ellipse((a - r * S, b - r * S, a + r * S, b + r * S), fill=1)

    def tratto(x0, y0, x1, y1, w):
        L = math.hypot(x1 - x0, y1 - y0)
        if L:
            u, v = -(y1 - y0) / L * w / 2, (x1 - x0) / L * w / 2
            d.polygon([X(x0 + u, y0 + v), X(x1 + u, y1 + v), X(x1 - u, y1 - v), X(x0 - u, y0 - v)], fill=1)
        disco(x0, y0, w / 2); disco(x1, y1, w / 2)

    def piazzola(x, y, a):
        t, p = ap[a]
        if t == "C":
            disco(x, y, p[0] / 2)
        elif t == "R":
            d.polygon([X(x + i * p[0] / 2, y + j * p[1] / 2) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))], fill=1)
        elif t == "O":
            r = min(p[:2]) / 2; dx, dy = p[0] / 2 - r, p[1] / 2 - r
            tratto(x - dx, y - dy, x + dx, y + dy, 2 * r)
        elif t == "RoundRect":
            q = [(x + p[1 + 2 * k], y + p[2 + 2 * k]) for k in range(4)]
            d.polygon([X(*c) for c in q], fill=1)
            for a_, b_ in zip(q, q[1:] + q[:1]):
                tratto(*a_, *b_, 2 * p[0])
        else:
            raise SystemExit(f"apertura non prevista: {t} {macro.get(t, '')[:80]}")
    cur, a, reg, pts = (0.0, 0.0), None, False, []
    for ln in re.sub(r"%.*?%", "", g, flags=re.S).splitlines():
        if ln.startswith("G36"):
            reg, pts = True, []
        elif ln.startswith("G37"):
            if len(pts) > 2:
                d.polygon(pts, fill=1)
            reg = False
        elif m := re.fullmatch(r"D(\d+)\*", ln):
            a = m.group(1)
        elif ln.startswith(("G02", "G03", "G75")):
            raise SystemExit("archi non previsti nel rame")
        elif m := re.fullmatch(r"(?:G01)?(?:X(-?\d+))?(?:Y(-?\d+))?D0([123])\*", ln):
            p = (int(m.group(1)) / 1e6 if m.group(1) else cur[0], int(m.group(2)) / 1e6 if m.group(2) else cur[1])
            op = m.group(3)
            if reg:
                if op == "2":
                    if len(pts) > 2:
                        d.polygon(pts, fill=1)
                    pts = []
                pts.append(X(*p))
            elif op == "1":
                assert ap[a][0] == "C", "pista con apertura non rotonda"
                tratto(*cur, *p, ap[a][1][0])
            elif op == "3":
                piazzola(*p, a)
            cur = p
    assert "%LPC" not in g, "polarita' negativa non prevista"
    return np.array(img)


def confronta(fcu, bcu, fori, piazzole, W, H):
    """fori: [(x, y)] metallizzati. piazzole: [(nome, rete, x, y, strati)]. Restituisce gli errori e il numero di zone di rame."""
    lab, off = {}, {}
    n = 0
    for k, g in (("F", fcu), ("B", bcu)):
        lab[k], c = ndimage.label(disegna(g, W, H))
        off[k] = n; n += c
    par = list(range(n + 1))

    def root(i):
        while par[i] != i:
            par[i] = par[par[i]]; i = par[i]
        return i

    def zona(k, x, y):
        v = lab[k][int((H - y) * S), int(x * S)]
        return 0 if v == 0 else v + off[k]
    E = []
    for x, y in fori:
        a, b = zona("F", x, y), zona("B", x, y)
        if not (a and b):
            E.append(f"foro metallizzato senza rame in ({x:.2f}, {y:.2f})")
        else:
            par[root(a)] = root(b)
    rete_zone, zona_reti = {}, {}
    for nome, rete, x, y, strati in piazzole:
        for k in strati:
            z = zona(k, x, y)
            if not z:
                E.append(f"{nome}: nessun rame sullo strato {k}"); continue
            z = root(z)
            rete_zone.setdefault(rete, {}).setdefault(z, []).append(nome)
            zona_reti.setdefault(z, {}).setdefault(rete, []).append(nome)
    for r, zs in rete_zone.items():
        if len(zs) > 1:
            E.append(f"rete {r} interrotta: " + " / ".join(",".join(sorted(set(v))[:4]) for v in zs.values()))
    for z, rs in zona_reti.items():
        if len(rs) > 1:
            E.append("corto tra " + ", ".join(f"{r} ({v[0]})" for r, v in rs.items()))
    return E, len(zona_reti)
