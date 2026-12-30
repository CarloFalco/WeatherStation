"""Controlla sulla scheda finita i vincoli di disposizione che il DRC non vede (Python di KiCad).

  verifica_pcb.py             controlla weatherstation.kicad_pcb
  verifica_pcb.py --negativi  guasta la scheda in memoria, un difetto alla volta, e pretende che ogni difetto sia trovato
"""
import math
import sys
import pcbnew
from kicad_env import HW, PROJ

F, B = pcbnew.F_Cu, pcbnew.B_Cu
T, M = pcbnew.ToMM, pcbnew.FromMM
RF = ("/RF_ANT", "/RF_OUT", "/RF_UFL", "/RF_SMA")
NEG = ("/BAT_N", "/BAT_M", "/P_N")
# percorsi di potenza: rete, larghezza minima, piazzole da unire solo con piste almeno cosi' larghe
PERCORSI = [
    ("/PV_P", 2.0, "J19.1 Q5.3"), ("/VPS", 2.0, "Q5.2 Q10.2"), ("/VPV", 2.0, "Q10.3 C18.1"), ("/VPV", 1.4, "Q10.3 C19.1 Q4.2"),
    ("/BUCK_D", 1.8, "Q4.3 D6.2"), ("/BUCK_SW", 3.0, "D6.1 D7.1 L1.1"), ("/CSP", 2.0, "L1.2 R1.1"), ("/CHG_OUT", 2.0, "R1.2 C22.1 C23.1 JP7.2 J20.4"),
    ("/POW", 2.0, "J20.1 JP5.1 JP6.1 TP5.1"), ("/POW", 1.4, "J20.1 JP7.1"), ("/VBAT_IN", 2.0, "J20.2 F1.1"), ("/VBAT_IN", 1.6, "J20.2 JP5.2"),
    ("/BAT_P", 2.0, "J10.1 J20.3 JP6.2"), ("/BAT_N", 2.0, "J10.2 Q7.2 JP8.1"), ("/BAT_M", 2.0, "Q7.3 Q8.3"), ("/P_N", 2.0, "Q8.2 Q1.3 JP8.2 TP7.1"),
    ("GND", 1.6, "C18.2 C19.2 C22.2 C23.2 D7.2"),       # masse del buck sullo stesso rame dello strato superiore
]
# coppie di piazzole vicine: distanza massima tra i bordi, mm
VICINI = [("C19.1", "Q4.2", 4.5), ("C19.2", "D7.2", 3.0), ("Q4.3", "D6.2", 2.0), ("D6.1", "D7.1", 3.0), ("D6.1", "L1.1", 3.0), ("C20.1", "U3.9", 4.0), ("C20.2", "U3.1", 3.0),
          ("C21.1", "U3.5", 6.0), ("R24.1", "U3.5", 3.0), ("C24.1", "U4.5", 3.0), ("D14.3", "U4.5", 6.0), ("R36.2", "U4.5", 4.0), ("R32.2", "Q8.2", 2.0),
          ("D9.1", "Q1.1", 7.0), ("Q6.3", "Q1.1", 4.0), ("Q9.3", "Q1.1", 5.0), ("C28.1", "U5.2", 3.0), ("J26.1", "J10.1", 10.0), ("C6.1", "U6.13", 4.0), ("C4.1", "U6.13", 12.0)]
# coppie di componenti lontani: distanza minima tra gli ingombri, mm
LONTANI = [(a, b, 25.0) for a in ("U6", "J27", "J28") for b in ("L1", "Q4", "D7")] + [("U6", "U1", 5.0), ("J27", "U1", 25.0), ("J28", "U1", 25.0), ("U5", "D6", 25.0), ("U5", "L1", 15.0)]


def check(b):
    E = []
    ok = lambda c, m: E.append(m) if not c else None
    fps = {f.GetReference(): f for f in b.GetFootprints()}
    pads = {f"{r}.{p.GetNumber()}": p for r, f in fps.items() for p in f.Pads()}
    tracks = list(b.GetTracks())
    is_via = lambda t: t.GetClass() == "PCB_VIA"
    shp = lambda it, l: it.GetEffectiveShape(l)
    on = lambda it, l: it.IsOnLayer(l)

    def gap(a, c, layers=(F, B)):
        """Distanza tra i bordi di rame di due elementi, in mm (per bisezione su Collide)."""
        best = 999.0
        for l in layers:
            if on(a, l) and on(c, l):
                lo, hi = 0.0, 60.0
                if not shp(a, l).Collide(shp(c, l), M(hi)):
                    continue
                for _ in range(16):
                    m = (lo + hi) / 2
                    lo, hi = (lo, m) if shp(a, l).Collide(shp(c, l), M(m)) else (m, hi)
                best = min(best, hi)
        return best

    def gruppi(items):
        par = list(range(len(items)))

        def root(i):
            while par[i] != i:
                i = par[i]
            return i
        for i, a in enumerate(items):
            for j in range(i):
                c = items[j]
                if root(i) != root(j) and any(on(a, l) and on(c, l) and shp(a, l).Collide(shp(c, l), 0) for l in (F, B)):
                    par[root(i)] = root(j)
        return [root(i) for i in range(len(items))]

    # 1. percorsi di potenza
    for net, w, ps in PERCORSI:
        ps = ps.split()
        big = [t for t in tracks if t.GetNetname() == net and not is_via(t) and t.GetWidth() >= M(w) - 10 and (net != "GND" or t.GetLayer() == F)]
        vv = [t for t in tracks if t.GetNetname() == net and is_via(t) and t.GetWidth(F) >= M(.8)] if net != "GND" else []
        it = [pads[p] for p in ps] + big + vv + [p for k, p in pads.items() if p.GetNetname() == net and p.HasHole() and k not in ps and net != "GND"]
        ok(all(p.GetNetname() == net for p in it), f"{net}: piazzole su rete diversa")
        g = gruppi(it)
        ok(len(set(g[:len(ps)])) == 1, f"{net}: {ps} non uniti da piste larghe almeno {w} mm")
    # 2. vicinanza e lontananza
    for a, c, lim in VICINI:
        d = gap(pads[a], pads[c])
        ok(d <= lim, f"{a} e {c} distano {d:.1f} mm, massimo {lim}")
    cy = {r: f.GetCourtyard(pcbnew.F_CrtYd) for r, f in fps.items()}
    for a, c, lim in LONTANI:
        ba, bc = cy[a].BBox(), cy[c].BBox()
        dx = max(ba.GetLeft() - bc.GetRight(), bc.GetLeft() - ba.GetRight(), 0)
        dy = max(ba.GetTop() - bc.GetBottom(), bc.GetTop() - ba.GetBottom(), 0)
        ok(T(int(math.hypot(dx, dy))) >= lim, f"{a} e {c} distano {T(int(math.hypot(dx, dy))):.1f} mm, minimo {lim}")
    # 3. area del nodo che commuta
    area = 0
    ps = pcbnew.SHAPE_POLY_SET()
    for it in [t for t in tracks if t.GetNetname() == "/BUCK_SW"] + [p for p in pads.values() if p.GetNetname() == "/BUCK_SW"]:
        it.TransformShapeToPolygon(ps, F, 0, M(.01), pcbnew.ERROR_INSIDE)
    ps.Simplify()
    area = ps.Area() / 1e12
    ok(area <= 90, f"BUCK_SW: {area:.0f} mm2 di rame, massimo 90")
    # 4. Kelvin: dai pin 7 e 8 di U3 fino a R1 solo piste sottili, che toccano solo R1
    for net, pin, res in (("/CHG_OUT", "U3.7", "R1.2"), ("/CSP", "U3.8", "R1.1")):
        thin = [t for t in tracks if t.GetNetname() == net and (is_via(t) or t.GetWidth() <= M(.31))]
        altri = [p for p in pads.values() if p.GetNetname() == net and p is not pads[pin]]
        fat = [t for t in tracks if t.GetNetname() == net and not is_via(t) and t.GetWidth() > M(.31)]
        g = gruppi([pads[pin]] + thin)
        mia = [it for it, k in zip([pads[pin]] + thin, g) if k == g[0]]
        toc = {f"{p.GetParentFootprint().GetReference()}.{p.GetNumber()}" for p in altri if any(gap(p, t) < .001 for t in mia)}
        ok(toc == {res}, f"{net}: la pista di misura da {pin} tocca {sorted(toc)}, atteso solo {res}")
        for t in fat:
            if any(gap(t, m) < .001 for m in mia if m is not pads[pin]):
                d = gap(t, pads[res])
                ok(d < .001, f"{net}: la pista di misura prende corrente lontano da {res}")
    # 5. negativo della cella lontano dal GND
    zone = {l: [z for z in b.Zones() if not z.GetIsRuleArea() and z.GetNetname() == "GND" and z.IsOnLayer(l)] for l in (F, B)}
    fill = {l: zone[l][0].GetFilledPolysList(l) for l in (F, B)}
    neg = [t for t in tracks if t.GetNetname() in NEG] + [p for p in pads.values() if p.GetNetname() in NEG]
    for it in neg:
        for l in (F, B):
            if on(it, l):
                ok(not fill[l].Collide(shp(it, l), M(1.97)), f"piano GND a meno di 2 mm da {it.GetNetname()} su {b.GetLayerName(l)}")
    gnd = [t for t in tracks if t.GetNetname() == "GND"]
    dmin = min(gap(a, c) for a in neg for c in gnd)
    ok(dmin >= .3, f"GND a {dmin:.2f} mm dal negativo della cella")
    # 6. niente GND sotto J10
    for l in (F, B):
        q = pcbnew.SHAPE_POLY_SET(cy["J10"]); q.BooleanIntersection(fill[l])
        ok(q.Area() < 1e9, f"piano GND sotto J10 su {b.GetLayerName(l)}")
    ok(not any(shp(t, t.GetLayer() if not is_via(t) else F).Collide(cy["J10"], 0) for t in gnd), "piste o via GND sotto J10")
    # 7. antenna
    rf = [t for t in tracks if t.GetNetname() in RF]
    ok(rf and all(not is_via(t) and t.GetLayer() == F and abs(T(t.GetWidth()) - 1.42) < .005 for t in rf), "linea d'antenna: larghezza diversa da 1,42 mm, via o strato inferiore")
    for l in (B,):
        for t in rf:
            q = pcbnew.SHAPE_POLY_SET()
            t.TransformShapeToPolygon(q, F, M(1.5), M(.01), pcbnew.ERROR_INSIDE)
            for p in pads.values():                 # i fori di J28 e i suoi raggi termici interrompono la massa per forza
                if p.HasHole() and p.GetParentFootprint().GetReference() == "J28":
                    h = pcbnew.SHAPE_POLY_SET(); p.TransformShapeToPolygon(h, F, M(.9), M(.01), pcbnew.ERROR_INSIDE); q.BooleanSubtract(h)
            tot = q.Area(); q.BooleanIntersection(fill[l])
            ok(q.Area() > (.85 if t.GetNetname() == "/RF_SMA" else .97) * tot, f"massa interrotta sotto {t.GetNetname()} ({q.Area() / tot:.0%})")
    vg = [t.GetPosition() for t in gnd if is_via(t)] + [p.GetPosition() for p in pads.values() if p.GetNetname() == "GND" and p.HasHole()]
    for t in rf:
        n = max(1, round(T(t.GetLength())))
        for k in range(n + 1):
            x, y = (t.GetStart().x * (n - k) + t.GetEnd().x * k) / n, (t.GetStart().y * (n - k) + t.GetEnd().y * k) / n
            d = min(math.hypot(v.x - x, v.y - y) for v in vg) / 1e6
            ok(d <= 5, f"{t.GetNetname()}: via di massa piu' vicina a {d:.1f} mm")
    ok(abs(pads["R48.1"].GetPosition().x - pads["R49.1"].GetPosition().x) < M(.01) and abs(pads["R48.1"].GetPosition().y - pads["R49.1"].GetPosition().y) < M(.01), "R48 e R49 senza piazzola comune")
    u6 = fps["U6"].GetPosition()
    corpo = pcbnew.SHAPE_RECT(pcbnew.VECTOR2I(u6.x - M(5.5), u6.y - M(8)), M(11), M(16))
    sotto = pcbnew.SHAPE_RECT(pcbnew.VECTOR2I(b.GetDesignSettings().GetAuxOrigin().x, u6.y - M(8)), u6.x + M(8) - b.GetDesignSettings().GetAuxOrigin().x, M(16))
    for t in tracks:
        if t.GetNetname() != "GND" or not is_via(t):
            ok(is_via(t) or t.GetLayer() == B or not shp(t, F).Collide(corpo, 0), f"pista {t.GetNetname()} sotto il modulo radio, strato superiore")
            ok((not is_via(t) and t.GetLayer() == F) or not shp(t, B).Collide(sotto, 0), f"{t.GetNetname()} taglia la massa sotto modulo o antenna")
    for r in ("J27", "J28"):
        ok(T(cy[r].BBox().GetLeft() - b.GetDesignSettings().GetAuxOrigin().x) < 3, f"{r} non e' sul bordo")
    # 8. NTC lontana dal nodo che commuta
    ntc = [t for t in tracks if t.GetNetname() == "/NTC_T"]
    sw = [t for t in tracks if t.GetNetname() in ("/BUCK_SW", "/BUCK_D")]
    d = min((math.hypot(max(a.GetBoundingBox().GetLeft() - c.GetBoundingBox().GetRight(), c.GetBoundingBox().GetLeft() - a.GetBoundingBox().GetRight(), 0),
                        max(a.GetBoundingBox().GetTop() - c.GetBoundingBox().GetBottom(), c.GetBoundingBox().GetTop() - a.GetBoundingBox().GetBottom(), 0)) for a in ntc for c in sw), default=0) / 1e6
    ok(d >= 15, f"pista NTC a {d:.1f} mm da BUCK_SW, minimo 15")
    # 9. tutto sullo strato superiore
    ok(not any(f.IsFlipped() for f in fps.values()), "componenti sullo strato inferiore")
    info = f"BUCK_SW {area:.0f} mm2, rame GND piu' vicino al negativo della cella {dmin:.2f} mm (piste e via), pista NTC a {d:.0f} mm da BUCK_SW"
    return list(dict.fromkeys(E)), info


def negativi():
    path = str(HW / f"{PROJ}.kicad_pcb")
    fp = lambda b, r: next(f for f in b.GetFootprints() if f.GetReference() == r)
    tr = lambda b, n, w=0: [t for t in b.GetTracks() if t.GetNetname() == n and t.GetClass() == "PCB_TRACK" and t.GetWidth() >= M(w)]

    def stringi(net):
        return lambda b: [t.SetWidth(M(.5)) for t in tr(b, net)]

    def sposta(ref, dx, dy):
        return lambda b: fp(b, ref).Move(pcbnew.VECTOR2I(M(dx), M(dy)))

    def pista(net, layer, x0, y0, x1, y1, w=.4):
        def f(b):
            o = b.GetDesignSettings().GetAuxOrigin()
            t = pcbnew.PCB_TRACK(b); t.SetNet(b.FindNet(net)); t.SetLayer(layer); t.SetWidth(M(w))
            t.SetStart(pcbnew.VECTOR2I(o.x + M(x0), o.y - M(121 - y0))); t.SetEnd(pcbnew.VECTOR2I(o.x + M(x1), o.y - M(121 - y1))); b.Add(t)
        return f

    def zona_piena(b):              # piano GND rifatto senza la regola dei 2 mm
        for z in b.Zones():
            if not z.GetIsRuleArea() and z.GetNetname() == "GND" and z.IsOnLayer(F):
                q = pcbnew.SHAPE_POLY_SET(z.Outline()); z.SetFilledPolysList(F, q)
    casi = [
        ("percorso batteria stretto", stringi("/BAT_N"), "piste larghe"), ("ritorno del buck stretto", stringi("GND"), "GND: ["),
        ("C19 lontano da Q4", sposta("C19", 0, 8), "C19.1 e Q4.2"), ("C28 lontano da U5", sposta("C28", -8, 0), "C28.1 e U5.2"), ("radio vicino al buck", sposta("U6", 30, -45), "U6 e L1"),
        ("Kelvin di CSP collegata alla bobina", pista("/CSP", F, 61.4, 23.9, 52.5, 11.0, .3), "/CSP: la pista di misura"),
        ("GND sul negativo della cella", zona_piena, "meno di 2 mm"), ("pista GND accanto a BAT_N", pista("GND", F, 13.2, 3.0, 13.2, 9.0), "GND a"),
        ("linea d'antenna larga 1 mm", lambda b: [t.SetWidth(M(1)) for t in tr(b, "/RF_OUT")], "larghezza diversa"),
        ("pista sotto l'antenna", pista("3V3", B, 8.0, 66.0, 8.0, 80.0), "taglia la massa"), ("pista sotto il modulo", pista("3V3", F, 25.0, 72.0, 25.0, 88.0), "sotto il modulo radio"),
        ("via di massa dell'antenna tolte", lambda b: [b.Delete(t) for t in list(b.GetTracks()) if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND"], "via di massa"),
        ("NTC accanto al buck", pista("/NTC_T", B, 60.0, 15.0, 60.0, 25.0), "pista NTC"), ("BUCK_SW troppo grande", pista("/BUCK_SW", F, 62.0, 10.0, 62.0, 25.0, 8), "BUCK_SW:"),
        ("R49 separata dal bivio", sposta("R49", 0, 1), "piazzola comune"),
    ]
    bad = 0
    for nome, f, atteso in casi:
        b = pcbnew.LoadBoard(path); f(b)
        e, _ = check(b)
        trovato = any(atteso in m for m in e)
        bad += not trovato
        print(f"  {'trovato' if trovato else 'NON TROVATO'}: {nome} ({len(e)} segnalazioni)")
    print(f"prove negative {len(casi)}, non trovate {bad}")
    return bad


if __name__ == "__main__":
    if "--negativi" in sys.argv:
        sys.exit(bool(negativi()))
    e, info = check(pcbnew.LoadBoard(str(HW / f"{PROJ}.kicad_pcb")))
    print("vincoli di disposizione:", info + ",", "errori", len(e))
    for m in e:
        print("ERRORE:", m)
    sys.exit(bool(e))
