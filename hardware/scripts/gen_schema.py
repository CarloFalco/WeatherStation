"""Genera weatherstation.kicad_sch (foglio unico A3) e i file di progetto.

Riproducibile: stesse entrate -> stesso file (UUID deterministici).
Coordinate in mm sul foglio, y verso il basso, griglia 1,27.
"""
import copy
import json
import math
import subprocess
import uuid
from kicad_env import CLI, HW, PROJ, SHARE
from sexp import Q, parse, dump, get, getall

REV, DATE = "2.0", "2026-12-28"
NS = uuid.UUID("5b0c5f0e-4c36-4d0e-9a0d-3f2f6f1f0c06")
ROOT_UUID = str(uuid.uuid5(NS, "root"))
_n = 0


def uid(tag):
    global _n
    _n += 1
    return Q(uuid.uuid5(NS, f"{tag}/{_n}"))


# ------------------------------------------------------------ simboli di libreria
_libs, lib_symbols = {}, {}


def lib_symbol(lib, name):
    """Legge un solo simbolo: le librerie standard sono di vari MB, interpretarle per intero e' lento."""
    if lib not in _libs:
        path = HW / "lib/WeatherStation.kicad_sym" if lib == "WeatherStation" else SHARE / f"symbols/{lib}.kicad_sym"
        _libs[lib] = path.read_text(encoding="utf8")
    t = _libs[lib]
    i = t.index(f'\n\t(symbol "{name}"')
    return parse(t[i:t.index("\n\t)", i) + 3])


def load(lib_id):
    """Restituisce il simbolo appiattito (senza 'extends'), con nome completo di libreria."""
    if lib_id in lib_symbols:
        return lib_symbols[lib_id]
    lib, name = lib_id.split(":")
    s = lib_symbol(lib, name)
    ext = get(s, "extends")
    if ext:
        base = lib_symbol(lib, ext[1])
        assert not get(base, "extends"), lib_id
        mine = {p[1]: p for p in getall(s, "property")}
        base = [mine.pop(x[1], x) if isinstance(x, list) and x[0] == "property" else x for x in base]
        i = max(i for i, x in enumerate(base) if isinstance(x, list) and x[0] == "property") + 1
        base[i:i] = list(mine.values())
        for u in getall(base, "symbol"):
            u[1] = Q(name + u[1][len(ext[1]):])
        s = base
    s = copy.deepcopy(s)
    s[1] = Q(lib_id)
    lib_symbols[lib_id] = s
    return s


def lib_pins(lib_id):
    out = {}
    for u in getall(load(lib_id), "symbol"):
        for p in getall(u, "pin"):
            at = get(p, "at")
            out[str(get(p, "number")[1])] = (float(at[1]), float(at[2]))
    return out


# ------------------------------------------------------------ primitive del foglio
items, pinpos, used_pins = [], {}, set()
r2 = lambda v: round(v, 4)


def eff(size=1.27, just=None, hide=False, bold=False):
    f = ["font", ["size", size, size]] + ([["bold", "yes"]] if bold else [])
    e = ["effects", f] + ([["justify", *just.split()]] if just else [])
    return e + ([["hide", "yes"]] if hide else [])


def place(lib_id, ref, value, x, y, rot=0, mirror=None, fp="", ds="", ref_at=(2.54, -1.27, "left"), val_at=(2.54, 1.27, "left"),
          fields=None, dnp=False, in_bom=True, on_board=True, show_ref=True, show_val=True):
    sym = load(lib_id)
    a = math.radians(rot)
    c, s = round(math.cos(a)), round(math.sin(a))
    for num, (px, py) in lib_pins(lib_id).items():
        sx, sy = px, -py                              # libreria: y verso l'alto
        sx, sy = sx * c + sy * s, -sx * s + sy * c    # rotazione antioraria a video
        if mirror == "y":
            sx = -sx
        if mirror == "x":
            sy = -sy
        pinpos[(ref, num)] = (r2(x + sx), r2(y + sy))

    def prop(k, v, at, hide):
        dx, dy, j = at
        # KiCad ruota anche i testi: si compensa per tenerli orizzontali e con la giustificazione voluta
        ang = 90 if rot in (90, 270) else 0
        flip = {"left": "right", "right": "left"}
        jj = j
        if j in flip and ((rot in (90, 180)) != (mirror == ("x" if ang else "y"))):
            jj = flip[j]
        return ["property", Q(k), Q(v), ["at", r2(x + dx), r2(y + dy), ang], eff(1.27, None if jj == "center" else jj, hide)]
    node = ["symbol", ["lib_id", Q(lib_id)], ["at", x, y, rot]] + ([["mirror", mirror]] if mirror else [])
    node += [["unit", 1], ["exclude_from_sim", "no"], ["in_bom", "yes" if in_bom else "no"], ["on_board", "yes" if on_board else "no"],
             ["dnp", "yes" if dnp else "no"], ["uuid", uid(ref)],
             prop("Reference", ref, ref_at, not show_ref), prop("Value", value, val_at, not show_val),
             prop("Footprint", fp, (0, 0, "center"), True), prop("Datasheet", ds, (0, 0, "center"), True)]
    d = next((p[2] for p in getall(sym, "property") if p[1] == "Description"), "")
    node.append(prop("Description", d, (0, 0, "center"), True))
    for k, v in (fields or {}).items():
        node.append(prop(k, v, (0, 0, "center"), True))
    for num in lib_pins(lib_id):
        node.append(["pin", Q(num), ["uuid", uid(ref + num)]])
    node.append(["instances", ["project", Q(PROJ), ["path", Q("/" + ROOT_UUID), ["reference", Q(ref)], ["unit", 1]]]])
    items.append(node)


def P(ref, num):
    used_pins.add((ref, str(num)))
    return pinpos[(ref, str(num))]


segs = []


def wire(*pts):
    for a, b in zip(pts, pts[1:]):
        if a == b:
            continue
        assert a[0] == b[0] or a[1] == b[1], (a, b)
        segs.append((a, b))


def emit_wires():
    """Spezza i fili sui nodi e aggiunge i pallini di giunzione dove servono."""
    ends = {}
    for a, b in segs:
        for p in (a, b):
            ends[p] = ends.get(p, 0) + 1
    pts = set(ends) | set(pinpos.values())
    count = {}
    for a, b in segs:
        inner = [p for p in pts if p not in (a, b) and min(a[0], b[0]) <= p[0] <= max(a[0], b[0]) and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])
                 and (p[0] == a[0] == b[0] or p[1] == a[1] == b[1])]
        chain = sorted([a, b, *inner])
        for p, q in zip(chain, chain[1:]):
            items.append(["wire", ["pts", ["xy", *p], ["xy", *q]], ["stroke", ["width", 0], ["type", "default"]], ["uuid", uid("w")]])
            for k in (p, q):
                count[k] = count.get(k, 0) + 1
    for k in pinpos.values():
        count[k] = count.get(k, 0) + 1
    for k, c in sorted(count.items()):
        if c >= 3:
            items.append(["junction", ["at", *k], ["diameter", 0], ["color", 0, 0, 0, 0], ["uuid", uid("j")]])


def label(name, x, y, side="right"):
    """side = lato verso cui si estende il testo."""
    rot, j = (0, "left bottom") if side == "right" else (180, "right bottom")
    items.append(["label", Q(name), ["at", x, y, rot], eff(1.27, j), ["uuid", uid("l")]])


def text(t, x, y, size=1.27, bold=False):
    items.append(["text", Q(t), ["exclude_from_sim", "no"], ["at", x, y, 0], eff(size, "left top", bold=bold), ["uuid", uid("t")]])


def block(title, x0, y0, x1, y1):
    items.append(["rectangle", ["start", x0, y0], ["end", x1, y1], ["stroke", ["width", 0.15], ["type", "dash"]],
                  ["fill", ["type", "none"]], ["uuid", uid("b")]])
    text(title, x0 + 1.5, y0 + 1.5, 2.0, True)


def nc(ref, num):
    items.append(["no_connect", ["at", *P(ref, num)], ["uuid", uid("nc")]])


_p = 0


def power(name, x, y, rot=0):
    global _p
    _p += 1
    lib = "power:GND" if name == "GND" else f"WeatherStation:{name}"
    va = {("GND", 0): (0, 3.81, "center"), ("GND", 270): (-3.3, 0, "right"), ("x", 0): (0, -3.56, "center"), ("x", 90): (-3.3, 0, "right")}[
        ("GND" if name == "GND" else "x", rot)]
    place(lib, f"#PWR{_p:03d}", name, x, y, rot, val_at=va, show_ref=False, in_bom=False)


def flag(x, y, n):
    place("power:PWR_FLAG", f"#FLG{n:02d}", "PWR_FLAG", x, y, val_at=(0, -4.6, "center"), show_ref=False, in_bom=False)


# ------------------------------------------------------------ componenti
MPN_10U = "elettrolitico 10uF 25V bassa perdita (es. serie Nichicon UKL)"
FP_R = "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal"
FP_C = "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm"
FP_C10 = "Capacitor_THT:CP_Radial_D5.0mm_P2.00mm"
FP_C220 = "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm"
FP_D = "Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal"
FP_TO92 = "Package_TO_SOT_THT:TO-92_Inline_Wide"
RIF, DSH = "docs/riferimenti/", "hardware/datasheet/"
V = dict(ref_at=(2.79, -1.27, "left"), val_at=(2.79, 1.27, "left"))
H = dict(ref_at=(0, -2.29, "center"), val_at=(0, 2.54, "center"))


def R(ref, val, x, y, rot=0, dnp=False):
    place("Device:R", ref, val, x, y, rot, fp=FP_R, dnp=dnp, fields={"MPN": "film metallico 1% 1/4W"}, **(H if rot else V))


def C(ref, val, x, y, note="ceramico X7R 50V passo 5 mm"):
    place("Device:C", ref, val, x, y, fp=FP_C, fields={"MPN": note}, **V)


def CP(ref, val, x, y, fp, mpn, **f):
    place("Device:C_Polarized", ref, val, x, y, fp=fp, fields={"MPN": mpn, **f}, **V)


def D(ref, x, y):
    place("Diode:1N4148", ref, "1N4148", x, y, 270, fp=FP_D, ds=DSH + "1n4148_datasheet.pdf", fields={"MPN": "1N4148 (DO-35)"}, **V)


def TP(ref, net, x, y):
    place("Connector:TestPoint", ref, net, x, y, fp="WeatherStation:TestPoint_D2.0mm_Drill1.0mm", ref_at=(1.9, -4.3, "left"),
          val_at=(1.9, -2.3, "left"), in_bom=False)


def alimentazione():
    block("1. ALIMENTAZIONE  (batteria 1S -> INA3221 CH1 -> 3V3)", 12.7, 15.24, 200.66, 78.74)
    y = 40.64
    place("Connector_Generic:Conn_01x02", "J10", "BATTERIA JST-XH", 25.4, y, 0, "y", fp="Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
          ds="https://www.jst-mfg.com/product/pdf/eng/eXH.pdf", ref_at=(0, -3.81, "center"), val_at=(0, 6.35, "center"),
          fields={"MPN": "B2B-XH-A", "Nota": "1 = +, 2 = -; in alternativa al morsetto J24, mai due batterie insieme", "Da_confermare": "polarita' dei cavi JST gia' crimpati: misurarla prima di collegare"})
    text("1 = +\n2 = -", 17.78, y - 1.27)
    place("Device:Polyfuse", "F1", "PTC 1A MF-RHT100", 43.18, y, 90, fp="Fuse:Fuse_Bourns_MF-RHT100",
          fields={"MPN": "Bourns MF-RHT100", "Da_confermare": "resistenza a freddo da misurare (obiettivo <= 0,3 ohm)"},
          ref_at=(0, -4.8, "center"), val_at=(0, -2.8, "center"))
    R("R1", "10k", 55.88, y + 3.81)
    place("Transistor_FET:IRLZ44N", "Q1", "IRLZ44N", 55.88, y + 12.7, 270, "y", fp="Package_TO_SOT_THT:TO-220-3_Vertical",
          ds=DSH + "irlz44n_datasheet.pdf", ref_at=(0, 6.6, "center"), val_at=(0, 8.6, "center"),
          fields={"MPN": "IRLZ44NPbF", "Nota": "protezione inversione sul ritorno: 1=G 2=D 3=S, D verso batteria"})
    wire(P("J10", 1), (36.83, y)); label("BAT_P", 36.83, y, "left")
    f = P("F1", 1); wire(f, (f[0], y + 5.08)); label("VBAT_IN", f[0], y + 5.08)
    wire(P("J10", 2), (35.56, y + 2.54), (35.56, P("Q1", 2)[1]), P("Q1", 2))
    label("BAT_N", 36.83, P("Q1", 2)[1])
    g = P("Q1", 3)
    wire(g, (66.04, g[1]), (66.04, g[1] + 2.54)); power("GND", 66.04, g[1] + 2.54)
    wire(P("R1", 2), P("Q1", 1))
    TP("TP1", "VBAT", 66.04, y)
    power("VBAT", 74.93, y); flag(83.82, y, 1)
    CP("C1", "10uF", 91.44, y + 3.81, FP_C10, MPN_10U)
    C("C2", "1uF", 104.14, y + 3.81)
    place("Regulator_Linear:MCP1700x-330xxTO", "U2", "MCP1700-3302E/TO", 121.92, y, 0, "x", fp=FP_TO92, ds=RIF + "mcp1700_datasheet.pdf",
          ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), fields={"MPN": "MCP1700-3302E/TO", "Nota": "1=GND 2=VIN 3=VOUT"})
    C("C3", "1uF", 137.16, y + 3.81)
    place("Jumper:Jumper_2_Open", "JP1", "JP_PWR", 152.4, y, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
          ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02 + ponticello", "Nota": "aprire quando si programma via USB con J5 montato"})
    wire(P("F1", 2), P("R1", 1), P("TP1", 1), (74.93, y), (83.82, y), P("C1", 1), P("C2", 1), P("U2", 2))
    wire(P("U2", 3), P("C3", 1), P("JP1", 1)); label("LDO_OUT", 138.43, y)
    TP("TP2", "3V3", 165.1, y)
    power("3V3", 173.99, y); flag(182.88, y, 2)
    wire(P("JP1", 2), P("TP2", 1), (173.99, y), (182.88, y))
    for c in ("C1", "C2", "C3"):
        power("GND", *P(c, 2))
    power("GND", *P("U2", 1))
    text("Q1: batteria invertita -> canale e diodo chiusi, il GND del PCB resta scollegato.\n"
         "Il negativo batteria NON deve toccare il GND del PCB altrove (INA3221: GND solo dal connettore RJ).", 76.2, 58.42)
    text("JP1 CHIUSO = alimentazione dal PCB: il ponticello J5 della DevKit va TOLTO.\n"
         "JP1 APERTO = programmazione via USB con J5 montato (tabella delle combinazioni nel README).\n"
         "MAI JP1 chiuso + J5 montato + USB: con batteria assente o scarica VOUT di U2 supera VIN + 0,3 V.", 76.2, 66.04)


def ramo_sensori():
    block("2. RAMO SENSORI COMMUTATO  (3V3_SW, SENS_EN alto = acceso)", 12.7, 81.28, 200.66, 129.54)
    y = 111.76
    R("R2", "10k", 38.1, y, 90)
    label("SENS_EN", 20.32, y); wire((20.32, y), P("R2", 1))
    R("R3", "100k", 48.26, y + 3.81)
    place("Transistor_BJT:2N3904", "Q2", "2N3904", 58.42, y, fp=FP_TO92, ds=RIF + "2n3904_datasheet.pdf", ref_at=(5.08, -1.27, "left"),
          val_at=(5.08, 1.27, "left"), fields={"MPN": "2N3904 (alternativa PN2222A, stessa piedinatura)", "Nota": "1=E 2=B 3=C"})
    wire(P("R2", 2), P("R3", 1), P("Q2", 2)); power("GND", *P("R3", 2)); power("GND", *P("Q2", 1))
    R("R4", "4k7", 71.12, 101.6, 90)
    c = P("Q2", 3); wire(c, (c[0], 101.6), P("R4", 1))
    place("Device:R", "R5", "10k", 81.28, 97.79, fp=FP_R, fields={"MPN": "film metallico 1% 1/4W"}, ref_at=(-2.03, -1.27, "right"), val_at=(-2.03, 1.27, "right"))
    place("Transistor_BJT:Q_PNP_EBC", "Q3", "PN2907A", 91.44, 101.6, 0, "x", fp=FP_TO92, ds=RIF + "pn2907a_datasheet.pdf",
          ref_at=(5.08, -1.27, "left"), val_at=(5.08, 1.27, "left"), fields={"MPN": "PN2907A", "Nota": "1=E 2=B 3=C"})
    wire(P("R4", 2), P("R5", 2), P("Q3", 2))
    e, k = P("Q3", 1), P("Q3", 3)
    wire(e, (e[0], 93.98), P("R5", 1)); power("3V3", *P("R5", 1))
    CP("C7", "10uF", 114.3, y + 3.81, FP_C10, MPN_10U)
    C("C8", "100nF", 127, y + 3.81)
    place("Device:D_Zener", "D11", "SA5.0A", 142.24, y + 3.81, 270, fp="Diode_THT:D_DO-15_P10.16mm_Horizontal", ds=DSH + "sa5.0a_datasheet.pdf",
          fields={"MPN": "SA5.0A (TVS unidirezionale DO-15)", "Nota": "1=K; solo su ramo commutato (perdita fino a 600 uA)"}, **V)
    TP("TP3", "3V3_SW", 104.14, y)
    wire(k, (k[0], y), P("TP3", 1), P("C7", 1), P("C8", 1), P("D11", 1), (157.48, y), (167.64, y)); power("3V3_SW", 157.48, y); flag(167.64, y, 4)
    for ref, n in (("C7", 2), ("C8", 2), ("D11", 2)):
        power("GND", *P(ref, n))
    text("R3 obbligatorio (D-009): GPIO10 e' in alta\nimpedenza in deep sleep, il ramo resta spento.", 137.16, 88.9)


def ingresso(x0, y, sig, ext, rail, rs, diodes, pull=None, cap=None, sel=None, down=None):
    """MCU - [pull-up] - [C] - R serie - coppia di diodi - connettore."""
    pts = [(x0, y)]
    label(sig, x0, y)
    if pull:
        ref, val = pull
        R(ref, val, x0 + 17.78, y - 3.81, dnp=bool(sel)); pts.append(P(ref, 2))
        if sel:      # resistenza non montata, capo alto scelto da un ponticello a 3 poli
            place("Jumper:Jumper_3_Open", sel, "PULL-UP ANEMO", x0 + 17.78, y - 11.43, fp="Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
                  ref_at=(0, -8.2, "center"), val_at=(0, -6.2, "center"),
                  fields={"MPN": "strip 1x03 + ponticello", "Nota": "1-2: 3V3 fisso; 2-3: 3V3_SW; aperto (default): pull-up interno di GPIO3"})
            assert P(sel, 2) == P(ref, 1)
            a, b = P(sel, 1), P(sel, 3)
            wire(a, (a[0] - 5.08, a[1])); power("3V3", a[0] - 5.08, a[1]); wire(b, (b[0] + 5.08, b[1])); power("3V3_SW", b[0] + 5.08, b[1])
            text("NON MONTATA", x0 + 20.57, y - 1.27, 1.0)
        else:
            power(rail, *P(ref, 1))
    if down:
        R(*down, x0 + 15.24, y + 3.81); power("GND", *P(down[0], 2)); pts.append(P(down[0], 1))
    if cap:
        C(cap[0], cap[1], x0 + 26.67, y + 3.81); power("GND", *P(cap[0], 2)); pts.append(P(cap[0], 1))
    R(rs[0], rs[1], x0 + 40.64, y, 90)
    wire(*pts, P(rs[0], 1))
    up, dn = diodes
    D(up, x0 + 53.34, y - 3.81); D(dn, x0 + 53.34, y + 3.81)
    power(rail, *P(up, 1)); power("GND", *P(dn, 2))
    wire(P(rs[0], 2), P(up, 2), (x0 + 76.2, y)); P(dn, 1)
    label(ext, x0 + 76.2, y, "left")


def ingressi():
    block("3. INGRESSI E BUS VERSO I CAVI  (filtro, serie, clamp ESD 1N4148)", 12.7, 132.08, 200.66, 233.68)
    a, b = 17.78, 109.22
    ingresso(a, 152.4, "RAIN", "RAIN_EXT", "3V3", ("R9", "1k"), ("D1", "D2"), ("R8", "47k"), ("C9", "100nF"))
    ingresso(a, 185.42, "ANEMO", "ANEMO_EXT", "3V3", ("R11", "1k"), ("D3", "D4"), ("R10", "100k"), ("C10", "10nF"), sel="JP4")
    ingresso(b, 152.4, "I2C_SDA", "SDA_EXT", "3V3_SW", ("R14", "100"), ("D5", "D6"), ("R13", "4k7"))
    ingresso(b, 180.34, "I2C_SCL", "SCL_EXT", "3V3_SW", ("R16", "100"), ("D7", "D8"), ("R15", "4k7"))
    ingresso(b, 208.28, "SOIL_ADC", "SOIL_EXT", "3V3_SW", ("R17", "1k"), ("D9", "D10"), None, ("C11", "100nF"), down=("R21", "1M"))
    y = 212.09
    label("BTN_RESET", a, y)
    R("R12", "47k", a + 17.78, y - 3.81); power("3V3", *P("R12", 1))
    C("C12", "100nF", a + 26.67, y + 3.81); power("GND", *P("C12", 2))
    place("Switch:SW_Push", "SW1", "RESET CONFIG 3 s", a + 45.72, y, fp="Button_Switch_THT:SW_PUSH_6mm", ref_at=(0, -5.6, "center"),
          val_at=(0, -3.6, "center"), fields={"MPN": "pulsante 6x6 mm THT", "Nota": "premuto 3 s ripristina la configurazione di default (spec 02)"})
    wire((a, y), P("R12", 2), P("C12", 1), P("SW1", 1))
    s = P("SW1", 2); wire(s, (s[0], y + 2.54)); power("GND", s[0], y + 2.54)
    text("ANEMO: pull-up interno di GPIO3 solo durante la misura (D-020): il rotore puo' fermarsi col reed chiuso. R10 e JP4 sono l'alternativa esterna.\n"
         "JP4: 1-2 = 3V3 fisso (33 uA se il reed resta chiuso), 2-3 = 3V3_SW, aperto = pull-up interno (default). R21: senza sonda SOIL_ADC legge 0.", a, 225.5)
    text("SDA/SCL: tenere GPIO6 e GPIO7 in alta impedenza quando SENS_EN = 0 (altrimenti alimentano 3V3_SW dai diodi).", a, 230.2)


def devkit():
    block("4. ESP32-C6-DevKitC-1", 203.2, 15.24, 299.72, 97.79)
    cx, cy = 251.46, 62.23
    place("WeatherStation:ESP32-C6-DevKitC-1", "U1", "ESP32-C6-DevKitC-1", cx, cy, fp="WeatherStation:ESP32-C6-DevKitC-1",
          ds=RIF + "esp32-c6-devkitc-1_schematic_v1.4.pdf", ref_at=(0, -23.0, "center"), val_at=(0, 23.2, "center"),
          fields={"MPN": "ESP32-C6-DevKitC-1 + 2 strip femmina 1x16", "Nota": "togliere J5 se JP1 e' chiuso"})
    sig = {"J1-5": "I2C_SDA", "J1-6": "I2C_SCL", "J1-7": "SOIL_ADC", "J1-8": "RAIN", "J1-10": "SENS_EN", "J1-11": "GPIO11",
           "J1-12": "BTN_RESET", "J1-13": "ANEMO", "J3-5": "LORA_DIO0", "J3-6": "LORA_RST", "J3-7": "LORA_SCK", "J3-8": "LORA_MISO",
           "J3-9": "LORA_MOSI", "J3-10": "LORA_NSS"}
    for num in lib_pins("WeatherStation:ESP32-C6-DevKitC-1"):
        x, y = P("U1", num)
        left = num.startswith("J1")
        if num in sig:
            x2 = x - 15.24 if left else x + 15.24
            wire((x, y), (x2, y)); label(sig[num], x2, y, "right" if left else "left")
        elif num == "J1-1":
            wire((x, y), (x - 5.08, y), (x - 5.08, 24.13)); power("3V3", x - 5.08, 24.13)
            CP("C17", "10uF", 232.41, 27.94, FP_C10, MPN_10U); C("C5", "100nF", 245.11, 27.94)
            wire((x - 5.08, 24.13), P("C17", 1), P("C5", 1)); power("GND", *P("C17", 2)); power("GND", *P("C5", 2))
            text("C17, C5 accanto a J1-1:\ncon J5 tolto il modulo\nperde C1 e C2 della DevKit.", 262.89, 22.86)
        elif num in ("J1-15", "J3-1", "J3-12", "J3-15"):
            pass
        else:
            nc("U1", num)
    x, y = P("U1", "J1-15"); wire((x, y), (x - 5.08, y)); power("GND", x - 5.08, y)
    bus = P("U1", "J3-1")[0] + 20.32
    for num in ("J3-1", "J3-12", "J3-15"):
        x, y = P("U1", num); wire((x, y), (bus, y))
    wire((bus, P("U1", "J3-1")[1]), (bus, P("U1", "J3-12")[1]), (bus, P("U1", "J3-15")[1]), (bus, 85.09)); power("GND", bus, 85.09)
    text("3V3 (J1-1) = rete ESP_3V3, lato modulo di J5 (schemi v1.2 e v1.4).\n"
         "GPIO16/TX tocca il CP2102N spento: niente console UART0 in campo.", 205.74, 91.44)


def lora():
    block("5. RADIO LoRa SX1276 868 MHz", 203.2, 100.33, 299.72, 172.72)
    cx, cy = 251.46, 121.92
    place("WeatherStation:LoRa_SX1276_8pin", "J17", "LoRa SX1276", cx, cy, fp="WeatherStation:LoRa_SX1276_Header_1x08", ds=RIF + "sx1276_datasheet.pdf",
          ref_at=(0, -13.2, "center"), val_at=(0, 13.4, "center"),
          fields={"MPN": "breakout SX1276 868 MHz 8 pin", "Da_confermare": "ingombro, ordine pin; fila A passo 2,54 oppure fila B JST XH 2,50 (v1.0), tacche verso la fila A"})
    for n, s in ((2, "LORA_DIO0"), (3, "LORA_RST"), (4, "LORA_NSS"), (5, "LORA_SCK"), (6, "LORA_MISO"), (7, "LORA_MOSI")):
        x, y = P("J17", n); wire((x, y), (x - 15.24, y)); label(s, x - 15.24, y)
    x, y = P("J17", 1); wire((x, y), (x - 20.32, y), (x - 20.32, y + 2.54)); power("GND", x - 20.32, y + 2.54)
    yr = 146.05
    CP("C4", "220uF", 213.36, yr + 3.81, FP_C220, "elettrolitico 220uF 10V bassa perdita (es. serie Nichicon UKL)")
    C("C6", "100nF", 226.06, yr + 3.81)
    x, y = P("J17", 8)
    wire((x, y), (x, yr), P("C6", 1), P("C4", 1), (208.28, yr)); power("3V3", 208.28, yr)
    power("GND", *P("C4", 2)); power("GND", *P("C6", 2))
    text("C4, C6 accanto al modulo.\nSempre alimentata: sleep via software.\nJ17: due file di fori in parallelo, passo 2,54 (strip) e 2,50 (JST XH come sulla v1.0).", 205.74, 162.56)
    # stati definiti in deep sleep (GPIO18/19/21 in alta impedenza)
    yb = 151.13
    for i, (ref, s, up) in enumerate((("R18", "LORA_NSS", True), ("R19", "LORA_SCK", False), ("R20", "LORA_MOSI", False))):
        x = 254.0 + 15.24 * i
        R(ref, "100k", x, yb)
        if up:
            power("3V3", *P(ref, 1)); p = P(ref, 2)
            wire(p, (x, p[1] + 2.54)); label(s, x, p[1] + 2.54)
        else:
            p = P(ref, 1); wire(p, (x, p[1] - 2.54)); label(s, x, p[1] - 2.54); power("GND", *P(ref, 2))
    text("R18-R20: ingressi SPI mai flottanti in deep sleep.", 246.38, 162.56)


def varie():
    block("6. ESPANSIONE, MASSA, FISSAGGIO", 203.2, 175.26, 299.72, 233.68)
    place("Connector_Generic:Conn_01x04", "J18", "ESPANSIONE", 251.46, 193.04, fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
          ref_at=(2.54, 0, "left"), val_at=(2.54, 2.54, "left"), fields={"MPN": "strip 1x04", "Nota": "1=GND 2=GPIO11 3=3V3_SW 4=3V3"})
    x, y = P("J18", 1); wire((x, y), (x - 2.54, y)); power("GND", x - 2.54, y, 270)
    x, y = P("J18", 2); wire((x, y), (x - 17.78, y)); label("GPIO11", x - 17.78, y)
    x, y = P("J18", 3); wire((x, y), (x - 2.54, y)); power("3V3_SW", x - 2.54, y, 90)
    x, y = P("J18", 4); wire((x, y), (x - 17.78, y)); power("3V3", x - 17.78, y, 90)
    TP("TP4", "GND", 213.36, 210.82); flag(224.79, 210.82, 3)
    wire(P("TP4", 1), (218.44, 210.82), (224.79, 210.82)); wire((218.44, 210.82), (218.44, 213.36)); power("GND", 218.44, 213.36)
    for i in range(4):
        place("Mechanical:MountingHole", f"H{i+1}", "M3", 241.3 + 12.7 * i, 215.9, fp="MountingHole:MountingHole_3.2mm_M3",
              ref_at=(0, -4.6, "center"), val_at=(0, 4.2, "center"), in_bom=False)


def rj():
    block("7. CONNETTORI RJ 6 POSIZIONI  (pin 1 e 6 non collegati)", 302.26, 15.24, 407.67, 250.19)
    common = dict(fp="WeatherStation:RJ_6P6C_v1.0", ds=DSH + "rj25_wayconn_mjea-660x1_drawing.pdf", ref_at=(6.35, -1.27, "left"), val_at=(6.35, 1.27, "left"))
    f = {"MPN": "presa RJ 6P6C (tipo Wayconn MJEA-660X1)", "Da_confermare": "modello reale: controllo con stampa 1:1"}
    x0 = 367.03

    def put(ref, val, cy, nets):
        place("WeatherStation:RJ_6P6C", ref, val, x0, cy, fields=f, **common)
        nc(ref, 1); nc(ref, 6)
        for n in range(2, 6):
            net = nets.get(n)
            x, y = P(ref, n)
            if net is None:
                nc(ref, n)
            elif net == "GND":
                wire((x, y), (x - 5.08, y)); power("GND", x - 5.08, y, 270)
            elif net == "3V3_SW":
                wire((x, y), (x - 5.08, y)); power("3V3_SW", x - 5.08, y, 90)
            else:
                wire((x, y), (x - 21.59, y)); label(net, x - 21.59, y)
    i2c = {2: "GND", 3: "SCL_EXT", 4: "SDA_EXT", 5: "3V3_SW"}
    put("J11", "BME280", 38.1, i2c)
    put("J12", "INA3221", 64.77, i2c)
    put("J13", "AS5600 (DIR. VENTO)", 91.44, i2c)
    put("J14", "SONDA TERRENO", 118.11, {2: "GND", 3: "SOIL_EXT", 5: "3V3_SW"})
    for ref, val, cy, s, jp in (("J15", "PLUVIOMETRO", 144.78, "RAIN", "JP2"), ("J16", "ANEMOMETRO", 179.07, "ANEMO", "JP3")):
        put(ref, val, cy, {2: f"{s}_P2", 3: f"{s}_P3", 4: f"{s}_EXT"})
        place("Jumper:Jumper_3_Open", jp, f"GND {s}", 322.58, cy + 8.89, fp="Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
              ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"),
              fields={"MPN": "strip 1x03 + ponticello", "Nota": "1-2: GND su RJ pin 2 (cablaggio v1.0); 2-3: GND su RJ pin 3"})
        a, c, b = P(jp, 1), P(jp, 2), P(jp, 3)
        wire(a, (a[0] - 2.54, a[1])); label(f"{s}_P2", a[0] - 2.54, a[1], "left")
        wire(b, (b[0] + 2.54, b[1])); label(f"{s}_P3", b[0] + 2.54, b[1])
        power("GND", *c)
        text("ponticello 1-2: GND sul pin 2 (cavi v1.0)\nponticello 2-3: GND sul pin 3 (due poli centrali)", 340.36, cy + 11.43)
    yc = 220.98
    text("Disaccoppiamento 3V3_SW, un 100 nF accanto a J11, J12, J13, J14", 307.34, 209.55)
    xs = [320.04 + 17.78 * i for i in range(4)]
    for i, x in enumerate(xs):
        C(f"C{13+i}", "100nF", x, yc + 3.81); power("GND", *P(f"C{13+i}", 2))
    wire((309.88, yc), *[P(f"C{13+i}", 1) for i in range(4)]); power("3V3_SW", 309.88, yc)
    text("I connettori sono identici: serigrafare il nome di ognuno.", 307.34, 238.76)


def get_fp(node):
    return next((p[2] for p in getall(node, "property") if p[1] == "Footprint"), "")


def write_project():
    """Progetto con regole di scheda: spec 04, piu' severe dei minimi JLCPCB."""
    cls = lambda name, track, prio, clr=0.25, via=(0.8, 0.4): {"name": name, "clearance": clr, "track_width": track, "via_diameter": via[0], "via_drill": via[1],
                                               "microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_width": 0.3, "diff_pair_gap": 0.25,
                                               "priority": prio, "wire_width": 6, "bus_width": 12, "line_style": 0,
                                               "schematic_color": "rgba(0, 0, 0, 0.000)", "pcb_color": "rgba(0, 0, 0, 0.000)"}
    power_nets = ["GND", "3V3", "3V3_SW", "VBAT", "/LDO_OUT"]
    potenza = ["/PV_P", "/CHG_IN", "/CHG_BAT", "/BAT_P", "/BAT_N", "/VBAT_IN"]      # pannello, caricatore, batteria
    pro = {"board": {"design_settings": {
               "defaults": {"silk_text_size_h": 1.0, "silk_text_size_v": 1.0, "silk_text_thickness": 0.15},
               "rules": {"min_clearance": 0.25, "min_track_width": 0.3, "min_via_diameter": 0.7, "min_via_annular_width": 0.2,
                         "min_through_hole_diameter": 0.3, "min_copper_edge_clearance": 0.5, "min_hole_clearance": 0.25,
                         "min_hole_to_hole": 0.45, "min_text_height": 1.0, "min_text_thickness": 0.15, "min_silk_clearance": 0.0,
                         "min_resolved_spokes": 2, "min_connection": 0.0}}},
           "meta": {"filename": f"{PROJ}.kicad_pro", "version": 3},
           "net_settings": {"classes": [cls("Default", 0.4, 2147483647), cls("Power", 1.0, 1), cls("Potenza", 2.0, 0, 0.3, (1.6, 0.9))], "meta": {"version": 4},
                            "netclass_assignments": None, "netclass_patterns": [{"netclass": "Power", "pattern": n} for n in power_nets]
                                                 + [{"netclass": "Potenza", "pattern": n} for n in potenza]},
           "sheets": [[ROOT_UUID, "Root"]], "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
           "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []}, "text_variables": {}}
    (HW / f"{PROJ}.kicad_pro").write_text(json.dumps(pro, indent=2) + "\n", encoding="utf8", newline="\n")


def morsetti():
    block("8. MORSETTI DI POTENZA  (catena: pannello -> CH3 -> caricatore -> CH2 -> batteria -> CH1 -> scheda)", 12.7, 236.22, 200.66, 284.48)
    y = 251.46
    for i, (ref, val, a, b, nota) in enumerate((
            ("J19", "PANNELLO", "PV_P", "BAT_N", "1 = +, 2 = -"), ("J20", "INA3221 CH3", "PV_P", "CHG_IN", "1 = IN+, 2 = IN-"),
            ("J21", "CARICATORE IN", "CHG_IN", "BAT_N", "1 = +, 2 = -"), ("J22", "CARICATORE BAT", "CHG_BAT", "BAT_N", "1 = +, 2 = -"),
            ("J23", "INA3221 CH2", "CHG_BAT", "BAT_P", "1 = IN+, 2 = IN-"), ("J24", "BATTERIA", "BAT_P", "BAT_N", "1 = +, 2 = -; in alternativa a J10"),
            ("J25", "INA3221 CH1", "BAT_P", "VBAT_IN", "1 = IN+, 2 = IN-"))):
        x = 33.02 + 26.67 * i
        place("Connector:Screw_Terminal_01x02", ref, val, x, y, fp="WeatherStation:Morsetto_1x02_P5.08mm", ds=DSH + "phoenix_mkds_1.5_datasheet.pdf",
              ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"),
              fields={"MPN": "morsetto a vite 2 poli passo 5,08 (tipo Phoenix MKDS 1,5/ 2-5,08)", "Nota": nota, "Da_confermare": "modello acquistato: controllo con stampa 1:1"})
        for n, net in ((1, a), (2, b)):
            px, py = P(ref, n)
            wire((px, py), (px - 8.89, py)); label(net, px - 8.89, py)
    y = 270.51
    for i, (ref, val, a, b) in enumerate((("JP7", "SENZA INA CH3", "PV_P", "CHG_IN"), ("JP6", "SENZA INA CH2", "CHG_BAT", "BAT_P"), ("JP5", "SENZA INA CH1", "BAT_P", "VBAT_IN"))):
        x = 38.1 + 45.72 * i
        place("Jumper:Jumper_2_Open", ref, val, x, y, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_at=(0, -5.6, "center"),
              val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02", "Nota": "aperto (default) = corrente nello shunt; chiuso = canale scavalcato, solo senza INA3221"})
        l, r_ = P(ref, 1), P(ref, 2)
        wire(l, (l[0] - 8.89, l[1])); label(a, l[0] - 8.89, l[1]); wire(r_, (r_[0] + 8.89, r_[1])); label(b, r_[0] + 8.89, r_[1], "left")
    text("BAT_N: negativo di pannello, caricatore e batteria, a monte di Q1. MAI collegato al GND della scheda.\n"
         "JP5-JP7 chiusi = funzionamento senza modulo INA3221 (con il modulo montato la misura del canale legge circa 0).\n"
         "Una sola batteria: J24 oppure J10.", 17.78, 275.59)


def main():
    alimentazione(); ramo_sensori(); ingressi(); devkit(); lora(); varie(); rj(); morsetti()
    text("NOTE\n"
         "1. Solo foro passante. Nessun boost 5 V, nessun pull-up a 5 V.\n"
         "2. Sempre su 3V3: U1, radio, pull-up RAIN/BTN. Il resto e' su 3V3_SW.\n"
         "3. Moduli esterni: LED da rimuovere; AS5600 in modo 3,3 V; sonda terreno <= 3,3 V.\n"
         "4. Piedinature TO-92 dai datasheet citati nel README: altro produttore = ricontrollare.\n"
         "5. DA CONFERMARE: prese RJ (J11-J16), modulo LoRa (J17), F1, polarita' del cavo JST per J10,\n"
         "   morsetti a vite (J19-J25).", 205.74, 238.76)
    missing = {k for k in pinpos if not k[0].startswith("#")} - used_pins
    assert not missing, missing
    emit_wires()
    sch = ["kicad_sch", ["version", "20250114"], ["generator", Q("gen_schema")], ["generator_version", Q("9.0")], ["uuid", Q(ROOT_UUID)],
           ["paper", Q("A3")],
           ["title_block", ["title", Q("WeatherStation - stazione meteo LoRa ESP32-C6")], ["date", Q(DATE)], ["rev", Q(REV)],
            ["comment", 1, Q("Generato da hardware/scripts/gen_schema.py: non modificare a mano")],
            ["comment", 2, Q("Stato: progettato, non validato su hardware")]],
           ["lib_symbols", *lib_symbols.values()], *items,
           ["sheet_instances", ["path", Q("/"), ["page", Q("1")]]], ["embedded_fonts", "no"]]
    out = HW / f"{PROJ}.kicad_sch"
    out.write_text(dump(sch) + "\n", encoding="utf8", newline="\n")
    # Le tabelle elencano anche le librerie standard usate: ERC/DRC non dipendono dalla configurazione dell'utente
    fps = {get_fp(n).split(":")[0] for n in items if n[0] == "symbol" and get_fp(n)}
    for kind, libs, var, ext, loc in (("sym", {i.split(":")[0] for i in lib_symbols}, "KICAD10_SYMBOL_DIR", ".kicad_sym", "WeatherStation.kicad_sym"),
                                      ("fp", fps, "KICAD10_FOOTPRINT_DIR", ".pretty", "WeatherStation.pretty")):
        rows = [f'\t(lib (name "WeatherStation")(type "KiCad")(uri "${{KIPRJMOD}}/lib/{loc}")(options "")(descr "Libreria locale del progetto"))']
        rows += [f'\t(lib (name "{n}")(type "KiCad")(uri "${{{var}}}/{n}{ext}")(options "")(descr "Libreria standard KiCad 10"))'
                 for n in sorted(libs - {"WeatherStation"})]
        (HW / f"{kind}-lib-table").write_text(f"({kind}_lib_table\n\t(version 7)\n" + "\n".join(rows) + "\n)\n", encoding="utf8", newline="\n")
    write_project()
    r = subprocess.run([str(CLI), "sch", "upgrade", "--force", str(out)], capture_output=True, text=True)
    print("schema generato:", out.name, "| componenti:", len({k[0] for k in pinpos if not k[0].startswith("#")}), "| sch upgrade:", r.returncode, r.stderr.strip())


if __name__ == "__main__":
    main()
