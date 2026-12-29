"""Costruisce weatherstation.kicad_pcb. Si esegue con il Python di KiCad (modulo pcbnew); lo lancia build_pcb.py.

  gen_pcb.py piazza <netlist.xml> <out.dsn>   footprint, contorno, zone, serigrafia, file Specctra per Freerouting
  gen_pcb.py sbroglia <in.ses>                importa le piste, riempie i piani di massa, salva

Coordinate: mm dall'angolo in alto a sinistra della scheda, y verso il basso, riferite al pad 1; rotazione antioraria,
vista lato componenti. L'origine ausiliaria (export, meccanica.yaml) e' l'angolo in basso a sinistra, y verso l'alto.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import pcbnew
from kicad_env import HW, PROJ, SHARE

DY = 21.0                                           # fascia dei morsetti sul bordo alto; il resto della scheda sta DY piu' in basso
W, H = 100.0, 100.0 + DY
OX, OY = 100.0, 50.0                                # posizione della scheda sul foglio
PCB = HW / f"{PROJ}.kicad_pcb"
mm, tomm = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))
F, B = pcbnew.F_Cu, pcbnew.B_Cu

RJC = [11.25 + 15.5 * i for i in range(6)]          # assi delle prese RJ
RJY = 89.16 + DY                                         # pad 1: faccia della presa a filo del bordo inferiore
RADIO = (8.5, DY + 1.0, 38.5, DY + 31.0)                      # zona del modulo LoRa, senza rame (30 x 30: copre le due orientazioni)
ANT = (41.6, DY + 11.4, 48.0, DY + 32.0)                      # antenna della DevKit con 0,25 mm di margine sul lato del passaggio piste
RA, RB, RC = 74.6, 59.4, 45.2                       # file di componenti verticali

PLACE = {
    # DevKit coricata: USB a filo del bordo destro, antenna verso il centro, fila J1 verso i componenti
    "U1": (49.775, 33.13, 90), "J17": (34.0, 33.0, 270), "C4": (5.0, 36.0, 270), "C6": (6.0, 44.0, 0),
    "H1": (4, 4, 0), "H2": (96, 4, 0), "H3": (4, 80.5, 0), "H4": (96, 80.5, 0),
    # alimentazione
    "J10": (5.0, 56.0, 90), "F1": (12.5, 50.5, 0), "R1": (11.5, 56.5, 0), "Q1": (12.5, 64.5, 0), "C1": (25.0, 50.0, 270),
    "C2": (30.5, 49.5, 270), "U2": (24.5, 60.5, 0), "C3": (33.5, 58.0, 270), "JP1": (38.0, 59.0, 0),
    "TP1": (34.5, 50.0, 0), "TP2": (43.0, 60.0, 0), "TP3": (97.2, 64.0, 0), "TP4": (5.0, 67.0, 0),
    # accanto alla DevKit
    "C17": (49.8, 38.2, 0), "C5": (55.0, 37.0, 0), "R12": (62.5, 37.3, 0), "C12": (65.6, 40.7, 0),
    "J18": (76.0, 37.5, 90), "SW1": (89.0, 37.3, 0),
    # fila C: riposo SPI, interruttore 3V3_SW, pull-up opzionale
    "R18": (38.2, RC, 270), "R19": (41.9, RC, 270), "R20": (45.6, RC, 270), "R2": (49.3, RC, 270), "R3": (53.0, RC, 270),
    "Q2": (56.6, 47.4, 0), "Q3": (56.6, 54.1, 0), "R4": (64.8, RC, 270), "R5": (68.5, RC, 270), "D11": (72.6, 44.2, 270),
    "C7": (78.2, 49.5, 0), "C8": (76.0, 54.5, 0), "JP4": (88.6, 50.5, 90),
    # fila B: serie, pull-up, filtri
    "R14": (48.0, RB, 270), "R13": (51.7, RB, 270), "R16": (55.4, RB, 270), "R15": (59.1, RB, 270), "R17": (62.8, RB, 270),
    "R21": (66.5, RB, 270), "C11": (70.2, RB, 270), "R8": (74.0, RB, 270), "R9": (77.7, RB, 270), "C9": (81.4, RB, 270),
    "R11": (85.2, RB, 270), "R10": (88.9, RB, 270), "C10": (92.8, RB, 270),
    # fila A: diodi ESD, condensatori e ponticelli GND accanto alle prese
    "C13": (12.0, RA, 270), "D5": (18.0, RA, 270), "D6": (22.0, RA, 270), "C14": (26.0, RA, 270), "D7": (30.0, RA, 270),
    "D8": (34.0, RA, 270), "C15": (40.0, RA, 270), "D9": (46.0, RA, 270), "D10": (50.0, RA, 270), "C16": (54.5, RA, 270),
    "JP2": (59.5, RA, 0), "D1": (68.8, RA, 270), "D2": (72.4, RA, 270), "JP3": (78.5, RA, 0), "D3": (87.6, RA, 270), "D4": (91.2, RA, 270),
}
PLACE = {k: (x, y + DY, a) for k, (x, y, a) in PLACE.items()}
# Morsetti di potenza sul bordo alto, da sinistra a destra nell'ordine della catena; imbocco dei cavi verso l'alto.
# L'origine del footprint e' il polo 2, a destra; il polo 1 (+ oppure IN+) sta 5,08 mm piu' a sinistra.
MX0, MY, MP = 10.94, 4.9, 12.0
MORSETTI = ("J19", "J20", "J21", "J22", "J23", "J24", "J25")
for _i, _r in enumerate(MORSETTI):
    PLACE[_r] = (MX0 + MP * _i + 5.08, MY, 180)
for _r, _m in (("JP7", 1), ("JP6", 4), ("JP5", 6)):
    PLACE[_r] = (MX0 + MP * _m + 1.27, 17.6, 90)
PLACE["H1"], PLACE["H2"] = (4.0, 4.0, 0), (96.0, 4.0, 0)
for _i, _r in enumerate(("J11", "J12", "J13", "J14", "J15", "J16")):
    PLACE[_r] = (RJC[_i] + 2.55, RJY, 0)

# serigrafia: testo, x, y, altezza, rotazione, giustificazione (l, c, r)
SILK = [
    ("WeatherStation v2.0", 52, 4.2, 2.5, 0, "l"), ("2026-12  progettata, non validata", 52, 7.2, 1.0, 0, "l"),
    ("LoRa SX1276 868 MHz", 24, 25.0, 1.0, 0, "c"),
    ("BATTERIA (JST)", 3.2, 48.2, 1.0, 0, "l"), ("BATTERIA: J10 oppure", 1.4, 69.9, 1.0, 0, "l"), ("J24, mai due insieme", 1.4, 71.4, 1.0, 0, "l"), ("+", 9.6, 56.0, 1.5, 0, "c"), ("-", 9.6, 53.5, 1.5, 0, "c"),
    ("JP1 ALIMENTAZIONE", 22.5, 65.2, 1.0, 0, "l"), ("chiuso: da PCB, J5 TOLTO", 22.5, 66.8, 1.0, 0, "l"),
    ("aperto: da USB, J5 montato", 22.5, 68.4, 1.0, 0, "l"), ("MAI chiuso + J5 + USB", 22.5, 70.0, 1.0, 0, "l"),
    ("VBAT", 34.5, 47.7, 1.0, 0, "c"), ("3V3", 43.0, 57.7, 1.0, 0, "c"), ("3V3_SW", 97.2, 59.6, 1.0, 90, "c"), ("GND", 5.0, 64.8, 1.0, 0, "c"),
    ("J18 ESPANS.", 86.1, 40.8, 1.0, 90, "c"),
    ("GND", 76.0, 39.6, 1.0, 90, "r"), ("IO11", 78.54, 39.6, 1.0, 90, "r"), ("3V3_SW", 81.08, 39.6, 1.0, 90, "r"), ("3V3", 83.62, 39.6, 1.0, 90, "r"),
    ("RESET CONFIG", 98.8, 44.3, 1.0, 0, "r"), ("premi 3 s", 98.8, 45.9, 1.0, 0, "r"),
    ("JP4 PULL-UP ANEMO", 98.8, 47.9, 1.0, 0, "r"), ("1", 86.4, 50.5, 1.0, 0, "c"),
    ("1-2 = 3V3 fisso", 85.1, 52.95, 1.0, 0, "l"), ("2-3 = 3V3_SW", 85.1, 54.35, 1.0, 0, "l"), ("aperto = interno", 85.1, 55.75, 1.0, 0, "l"),
    ("R10 NON", 95.0, 67.0, 1.0, 0, "c"), ("MONTATA", 95.0, 68.5, 1.0, 0, "c"),
    ("JP2 GND PIOGGIA", 60.5, 72.0, 1.0, 0, "c"), ("RJ p.2", 61.7, RA + 1.27, 1.0, 0, "l"), ("RJ p.3", 61.7, RA + 3.81, 1.0, 0, "l"),
    ("JP3 GND ANEMO", 80.3, 72.0, 1.0, 0, "c"), ("RJ p.2", 80.7, RA + 1.27, 1.0, 0, "l"), ("RJ p.3", 80.7, RA + 3.81, 1.0, 0, "l"),
] + [(t, c, 84.9, 1.3, 0, "c") for c, t in zip(RJC, ("J11 BME280", "J12 INA3221", "J13 AS5600", "J14 TERRENO", "J15 PIOGGIA", "J16 ANEMOM."))]
SILK = [(t, x, y + DY, h, a, j) for t, x, y, h, a, j in SILK]
SILK += [("NEGATIVI (-): MAI AL GND", 32.6, 17.2, 1.0, 0, "l"), ("DELLA SCHEDA", 32.6, 18.8, 1.0, 0, "l"),
         ("JP5/6/7: chiudi", 66.6, 17.2, 1.0, 0, "l"), ("SOLO senza INA", 66.6, 18.8, 1.0, 0, "l")]
for _i, (_a, _b, _n) in enumerate((("+", "-", ("1 PANNELLO", "SOLARE")), ("IN+", "IN-", ("2 INA3221", "CH3")), ("+", "-", ("3 CARICAT.", "INGRESSO")),
                                   ("+", "-", ("4 CARICAT.", "USCITA BAT")), ("IN+", "IN-", ("5 INA3221", "CH2")), ("+", "-", ("6 BATTERIA", "(o J10)")),
                                   ("IN+", "IN-", ("7 INA3221", "CH1")))):
    _x, _h = MX0 + MP * _i, 1.0 if _a == "IN+" else 1.5
    SILK += [(_a, _x, 11.4, _h, 0, "c"), (_b, _x + 5.08, 11.4, _h, 0, "c"), (_n[0], _x + 2.54, 13.3, 1.0, 0, "c"), (_n[1], _x + 2.54, 14.9, 1.0, 0, "c")]
POTENZA = {"/PV_P", "/CHG_IN", "/CHG_BAT", "/BAT_P", "/BAT_N", "/VBAT_IN"}
HIDE_REF = {"H1", "H2", "H3", "H4", "J11", "J12", "J13", "J14", "J15", "J16", "J18", *MORSETTI, "TP1", "TP2", "TP3", "TP4"}      # nome gia' scritto accanto

REF_FIRST = {"C8": (82.95, 54.5, 90), "C17": (46.4, 38.2, 0), "C12": (73.3, 40.7, 0), "R12": (62.0, 39.9, 0), "Q3": (59.1, 50.45, 0)}
REF_FIRST = {k: (x, y + DY, a) for k, (x, y, a) in REF_FIRST.items()}

GND_AREA, GND_CENTRO, GND_N = (8.0, DY + 32.0, 48.0, DY + 50.0), (34.0, DY + 38.4), 4     # via di cucitura attorno al GND di J17


class Box:
    def __init__(self, l, t, r, b):
        self.l, self.t, self.r, self.b = l, t, r, b

    def hit(self, o, m=0.0):
        return self.l < o.r + m and o.l < self.r + m and self.t < o.b + m and o.t < self.b + m


def bbox(it):
    b = it.GetBoundingBox()
    return Box(tomm(b.GetLeft()) - OX, tomm(b.GetTop()) - OY, tomm(b.GetRight()) - OX, tomm(b.GetBottom()) - OY)


def add_text(board, t, x, y, size, rot, just):
    s = pcbnew.PCB_TEXT(board)
    s.SetText(t); s.SetLayer(pcbnew.F_SilkS); s.SetPosition(V(x, y))
    s.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size))); s.SetTextThickness(mm(round(max(0.15, size * 0.15), 3)))
    s.SetHorizJustify({"l": pcbnew.GR_TEXT_H_ALIGN_LEFT, "c": pcbnew.GR_TEXT_H_ALIGN_CENTER, "r": pcbnew.GR_TEXT_H_ALIGN_RIGHT}[just])
    s.SetTextAngle(pcbnew.EDA_ANGLE(rot, pcbnew.DEGREES_T))
    board.Add(s)
    return s


def zone(board, name, rect, net=None, keepout=False, layers=(F, B), tracks=False):
    z = pcbnew.ZONE(board)
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    z.SetZoneName(name)
    x0, y0, x1, y1 = rect
    o = z.Outline(); o.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        o.Append(V(x, y))
    if keepout:
        z.SetIsRuleArea(True)
        z.SetDoNotAllowTracks(not tracks); z.SetDoNotAllowVias(not tracks); z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
    else:
        z.SetNet(net); z.SetLocalClearance(mm(0.3)); z.SetMinThickness(mm(0.3))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.4)); z.SetThermalReliefSpokeWidth(mm(0.6))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    board.Add(z)
    return z


def place_refs(board, fps):
    """Sceglie per ogni riferimento una posizione libera attorno al componente."""
    pads = [bbox(p) for f in fps.values() for p in f.Pads()]
    bodies = {r: Box(*[tomm(v) for v in (c.GetLeft(), c.GetTop(), c.GetRight(), c.GetBottom())]) for r, f in fps.items()
              for c in [f.GetCourtyard(F_CY).BBox()]}
    for b in bodies.values():
        b.l -= OX; b.r -= OX; b.t -= OY; b.b -= OY
    taken = [bbox(d) for d in board.GetDrawings() if d.GetLayer() == pcbnew.F_SilkS]
    taken += [bbox(g) for f in fps.values() for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_SilkS and isinstance(g, pcbnew.PCB_TEXT)]
    bad = []
    for r, f in fps.items():
        t = f.Reference()
        t.SetTextSize(pcbnew.VECTOR2I(mm(1), mm(1))); t.SetTextThickness(mm(0.15)); t.SetKeepUpright(True)
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        if r in HIDE_REF:
            t.SetVisible(False); continue
        if r in ("U1", "J17"):
            taken.append(bbox(t)); continue
        c = bodies[r]
        cx, cy = (c.l + c.r) / 2, (c.t + c.b) / 2
        w = len(r) * 0.95
        cand = []
        for g in (0.75, 1.0, 1.4):
            cand += [(cx, c.t - g, 0), (cx, c.b + g, 0), (c.l + w / 2, c.t - g, 0), (c.r - w / 2, c.t - g, 0), (c.l + w / 2, c.b + g, 0), (c.r - w / 2, c.b + g, 0),
                     (c.r + g, cy, 90), (c.l - g, cy, 90), (c.r + w / 2 + g - .4, cy, 0), (c.l - w / 2 - g + .4, cy, 0),
                     (c.r + g, c.t + w / 2, 90), (c.l - g, c.t + w / 2, 90), (c.r + g, c.b - w / 2, 90), (c.l - g, c.b - w / 2, 90)]
        if r in REF_FIRST:
            cand.insert(0, REF_FIRST[r])
        for x, y, a in cand:
            t.SetTextAngle(pcbnew.EDA_ANGLE(a, pcbnew.DEGREES_T)); t.SetPosition(V(x, y))
            q = bbox(t)
            if q.l < .8 or q.t < .8 or q.r > W - .8 or q.b > H - .8:
                continue
            if any(q.hit(o, .1) for o in taken) or any(q.hit(o, .15) for o in pads) or any(q.hit(o) for k, o in bodies.items() if k != r):
                continue
            taken.append(q); break
        else:
            bad.append(r)
    if bad:
        print("riferimenti senza posto libero:", bad)
    return bad


F_CY = pcbnew.F_CrtYd


def piazza(netxml, dsn):
    root = ET.parse(netxml).getroot()
    PCB.unlink(missing_ok=True)
    board = pcbnew.NewBoard(str(PCB))
    ds = board.GetDesignSettings()
    ds.SetBoardThickness(mm(1.6)); ds.SetAuxOrigin(V(0, H)); ds.SetGridOrigin(V(0, H))
    tb = board.GetTitleBlock()
    tb.SetTitle("WeatherStation - stazione meteo LoRa ESP32-C6"); tb.SetRevision("2.0"); tb.SetDate("2026-12-28")
    tb.SetComment(0, "Generato da hardware/scripts/gen_pcb.py: non modificare a mano")

    nets = {}
    for n in root.iter("net"):
        ni = pcbnew.NETINFO_ITEM(board, n.get("name")); board.Add(ni)
        for nd in n.iter("node"):
            nets[(nd.get("ref"), nd.get("pin"))] = ni
    fps = {}
    for c in root.iter("comp"):
        ref = c.get("ref")
        lib, name = c.findtext("footprint").split(":")
        path = HW / "lib" if lib == "WeatherStation" else SHARE / "footprints"
        fp = pcbnew.FootprintLoad(str(path / f"{lib}.pretty"), name)
        x, y, rot = PLACE[ref]
        fp.SetFPID(pcbnew.LIB_ID(lib, name)); fp.SetReference(ref); fp.SetValue(c.findtext("value"))
        fp.SetPath(pcbnew.KIID_PATH("/" + c.findtext("tstamps").split()[0]))
        fp.SetField("Datasheet", c.findtext("datasheet") or "")
        fp.SetField("Description", c.findtext("description") or "")
        for f in c.iter("field"):
            if f.get("name") not in ("Footprint", "Datasheet", "Description"):
                fp.SetField(f.get("name"), f.text or "")
        for f in fp.GetFields():
            if not f.IsReference() and not f.IsValue():
                f.SetVisible(False)
        props = {p.get("name") for p in c.iter("property")}
        fp.SetDNP("dnp" in props); fp.SetExcludedFromBOM("exclude_from_bom" in props)
        board.Add(fp)
        fp.SetPosition(V(x, y)); fp.SetOrientationDegrees(rot)
        for p in fp.Pads():
            if (ref, p.GetNumber()) in nets:
                p.SetNet(nets[(ref, p.GetNumber())])
        fps[ref] = fp
    assert set(PLACE) == set(fps), set(PLACE) ^ set(fps)

    edge = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
    edge.SetLayer(pcbnew.Edge_Cuts); edge.SetStart(V(0, 0)); edge.SetEnd(V(W, H)); edge.SetWidth(mm(0.1)); board.Add(edge)
    zone(board, "radio_lora", RADIO, keepout=True)
    zone(board, "antenna_devkit_margine", ANT, keepout=True)
    # niente piano GND sotto i morsetti: un filo spellato non deve trovare il GND (D-016)
    zone(board, "morsetti_senza_gnd", (8.2, 0.5, 91.8, 10.4), keepout=True, tracks=True)
    gnd = board.FindNet("GND")
    for l, n in ((F, "GND_F"), (B, "GND_B")):
        zone(board, n, (0.5, 0.5, W - 0.5, H - 0.5), gnd, layers=(l,))
    for t in SILK:
        add_text(board, *t)
    for t, y in (("WeatherStation v2.0", 14.0), ("lato saldature", 17.0)):
        s = add_text(board, t, 24, DY + y, 1.5, 0, "c"); s.SetLayer(pcbnew.B_SilkS); s.SetMirrored(True)
    # quota di controllo per la stampa 1:1 (solo Dwgs.User)
    for a, b in (((0, -4), (100, -4)), ((0, -5.5), (0, -2.5)), ((100, -5.5), (100, -2.5))):
        g = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT); g.SetLayer(pcbnew.Dwgs_User); g.SetWidth(mm(0.15)); g.SetStart(V(*a)); g.SetEnd(V(*b)); board.Add(g)
    s = add_text(board, "stampa 1:1: questa linea misura 100,0 mm", 50, -6, 2, 0, "c"); s.SetLayer(pcbnew.Dwgs_User)
    bad = place_refs(board, fps)
    board.BuildConnectivity()
    pcbnew.SaveBoard(str(PCB), board)
    ok = pcbnew.ExportSpecctraDSN(board, str(dsn))
    print(f"piazzati {len(fps)} footprint, DSN: {ok}")
    return 0 if ok and not bad else 1


def cuci_gnd(board):
    """Aggiunge GND_N via dove i due piani hanno rame pieno e uniscono isole diverse, vicino al GND di J17."""
    import math
    fill = {z.GetLayer(): z.GetFilledPolysList(z.GetLayer()) for z in board.Zones() if not z.GetIsRuleArea()}
    pads = [bbox(p) for f in board.GetFootprints() for p in f.Pads()]
    silk = [bbox(d) for d in board.GetDrawings() if d.GetLayer() == pcbnew.F_SilkS]
    silk += [bbox(g) for f in board.GetFootprints() for g in [*f.GraphicalItems(), f.Reference()] if g.GetLayer() == pcbnew.F_SilkS and isinstance(g, pcbnew.PCB_TEXT)]

    vias = [(tomm(t.GetPosition().x) - OX, tomm(t.GetPosition().y) - OY) for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]

    def island(layer, x, y):
        ps = fill[layer]
        ring = [(x + .75 * math.cos(k * math.pi / 8), y + .75 * math.sin(k * math.pi / 8)) for k in range(16)]
        for i in range(ps.OutlineCount()):
            if all(ps.Contains(V(*q), i) for q in ring):
                return i
        return None
    main = {l: max(range(fill[l].OutlineCount()), key=lambda i: fill[l].Outline(i).Area()) for l in (F, B)}
    x0, y0, x1, y1 = GND_AREA
    cand = []
    for i in range(int((x1 - x0) * 4) + 1):
        for j in range(int((y1 - y0) * 4) + 1):
            x, y = x0 + i / 4, y0 + j / 4
            q = Box(x - .4, y - .4, x + .4, y + .4)
            if any(q.hit(o, .3) for o in pads) or any(q.hit(o, .1) for o in silk) or any(math.dist((x, y), v) < 2 for v in vias):
                continue
            isl = island(F, x, y), island(B, x, y)
            if None not in isl and (isl[0] == main[F]) != (isl[1] == main[B]):     # un lato sul piano principale, l'altro no
                cand.append((math.dist((x, y), GND_CENTRO), x, y))
    chosen = []
    for _, x, y in sorted(cand):
        if all(math.dist((x, y), c) >= 4 for c in chosen):
            chosen.append((x, y))
        if len(chosen) == GND_N:
            break
    for x, y in chosen:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(V(x, y)); v.SetWidth(mm(0.8)); v.SetDrill(mm(0.4)); v.SetLayerPair(F, B); v.SetNet(board.FindNet("GND"))
        board.Add(v)
    print("via GND aggiunte:", chosen)


def sbroglia(ses):
    board = pcbnew.LoadBoard(str(PCB))
    ok = pcbnew.ImportSpecctraSES(board, str(ses))
    board.BuildConnectivity()
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    cuci_gnd(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.BuildConnectivity()
    pcbnew.SaveBoard(str(PCB), board)
    tr = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
    fuori = {t.GetNetname() for t in tr if min(t.GetStart().y, t.GetEnd().y) < mm(OY + 19) and t.GetNetname() not in POTENZA}
    if fuori:
        print("ERRORE: piste di segnale nella fascia dei morsetti:", fuori)
        return 1
    print(f"SES: {ok}, piste {len(tr)}, via {len(board.GetTracks()) - len(tr)}, collegamenti mancanti {board.GetConnectivity().GetUnconnectedCount(False)}")
    return 0 if ok else 1


def raggi(pads):
    """Ruota di 30 gradi i raggi termici dei pad GND che il DRC trova con un solo raggio."""
    board = pcbnew.LoadBoard(str(PCB))
    todo = set(pads)
    for f in board.GetFootprints():
        for p in f.Pads():
            if f"{tomm(p.GetPosition().x):.3f},{tomm(p.GetPosition().y):.3f}" in todo:
                p.SetThermalSpokeAngleDegrees((p.GetThermalSpokeAngleDegrees() + 30) % 90)
                print("raggi ruotati:", f.GetReference(), p.GetNumber())
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(PCB), board)
    return 0


if __name__ == "__main__":
    cmd, args = sys.argv[1], sys.argv[2:]
    sys.exit({"piazza": lambda: piazza(*args), "sbroglia": lambda: sbroglia(*args), "raggi": lambda: raggi(args)}[cmd]())
