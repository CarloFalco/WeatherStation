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

REV, DATE = "3.0", "2026-12-29"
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
FP_SOT = "Package_TO_SOT_SMD:SOT-23_Handsoldering"
FP_R0805, FP_R1206 = "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder", "Resistor_SMD:R_1206_3216Metric_Pad1.30x1.75mm_HandSolder"
FP_C0805, FP_C1206 = "Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder", "Capacitor_SMD:C_1206_3216Metric_Pad1.33x1.80mm_HandSolder"
FP_SMA = "Diode_SMD:D_SMA_Handsoldering"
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


def BAV(ref, x, y):
    place("WeatherStation:BAV99", ref, "BAV99", x, y, fp=FP_SOT, ds=DSH + "bav99_diodes_datasheet.pdf",
          fields={"MPN": "BAV99 (Diodes Inc. BAV99-7-F)", "Nota": "1 = A1 (GND), 2 = K2 (alimentazione), 3 = linea"}, **V)


def TP(ref, net, x, y):
    place("Connector:TestPoint", ref, net, x, y, fp="WeatherStation:TestPoint_D2.0mm_Drill1.0mm", ref_at=(1.9, -4.3, "left"),
          val_at=(1.9, -2.3, "left"), in_bom=False)


def alimentazione():
    block("1. ALIMENTAZIONE  (batteria 1S -> INA3221 CH1 -> 3V3)", 12.7, 15.24, 200.66, 78.74)
    y = 40.64
    place("Connector_Generic:Conn_01x02", "J10", "BATTERIA JST-XH", 25.4, y, 0, "y", fp="Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
          ds="https://www.jst-mfg.com/product/pdf/eng/eXH.pdf", ref_at=(0, -3.81, "center"), val_at=(0, 6.35, "center"),
          fields={"MPN": "B2B-XH-A", "Nota": "1 = +, 2 = -; unico ingresso della batteria; fili AWG 22, 3 A massimi", "Da_confermare": "polarita' dei cavi JST gia' crimpati: misurarla prima di collegare"})
    text("1 = +\n2 = -", 17.78, y - 1.27)
    place("Device:Polyfuse", "F1", "PTC 1A MF-RHT100", 53.34, y, 90, fp="Fuse:Fuse_Bourns_MF-RHT100",
          fields={"MPN": "Bourns MF-RHT100", "Da_confermare": "resistenza a freddo da misurare (obiettivo <= 0,3 ohm)"},
          ref_at=(0, -4.8, "center"), val_at=(0, -2.8, "center"))
    p = P("J10", 1); wire(p, (36.83, y)); label("BAT_P", 36.83, y, "left")
    p = P("J10", 2); wire(p, (36.83, p[1])); label("BAT_N", 36.83, p[1], "left")
    f = P("F1", 1); wire(f, (f[0], y + 5.08)); label("VBAT_IN", f[0], y + 5.08)
    TP("TP1", "VBAT", 66.04, y)
    power("VBAT", 74.93, y); flag(83.82, y, 1)
    CP("C1", "10uF", 91.44, y + 3.81, FP_C10, MPN_10U)
    C("C2", "1uF", 104.14, y + 3.81)
    place("Regulator_Linear:MCP1700x-330xxTO", "U2", "MCP1700-3302E/TO", 121.92, y, 0, "x", fp=FP_TO92, ds=RIF + "mcp1700_datasheet.pdf",
          ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), fields={"MPN": "MCP1700-3302E/TO", "Nota": "1=GND 2=VIN 3=VOUT"})
    C("C3", "1uF", 137.16, y + 3.81)
    place("Jumper:Jumper_2_Open", "JP1", "JP_PWR", 152.4, y, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
          ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02 + ponticello", "Nota": "aprire quando si programma via USB con J5 montato"})
    wire(P("F1", 2), P("TP1", 1), (74.93, y), (83.82, y), P("C1", 1), P("C2", 1), P("U2", 2))
    wire(P("U2", 3), P("C3", 1), P("JP1", 1)); label("LDO_OUT", 138.43, y)
    TP("TP2", "3V3", 165.1, y)
    power("3V3", 173.99, y); flag(182.88, y, 2)
    wire(P("JP1", 2), P("TP2", 1), (173.99, y), (182.88, y))
    for c in ("C1", "C2", "C3"):
        power("GND", *P(c, 2))
    power("GND", *P("U2", 1))
    text("VBAT_IN arriva dal canale CH1 dell'INA3221 (riquadro 8). La batteria si collega solo qui, su J10.\n"
         "Il negativo della batteria (BAT_N) NON e' il GND: tra i due ci sono Q7, Q8 e Q1 (riquadro 10).", 76.2, 58.42)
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
    """MCU - [pull-up] - [C] - R serie - BAV99 - connettore."""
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
    BAV(diodes, x0 + 63.5, y)
    power(rail, *P(diodes, 2)); power("GND", *P(diodes, 1))
    e = P(diodes, 3); wire(P(rs[0], 2), e); label(ext, e[0], y, "left")


def ingressi():
    block("3. INGRESSI E BUS VERSO I CAVI  (filtro, serie, clamp ESD BAV99)", 12.7, 132.08, 200.66, 233.68)
    a, b = 17.78, 109.22
    ingresso(a, 152.4, "RAIN", "RAIN_EXT", "3V3", ("R9", "1k"), "D1", ("R8", "47k"), ("C9", "100nF"))
    ingresso(a, 185.42, "ANEMO", "ANEMO_EXT", "3V3", ("R11", "1k"), "D2", ("R10", "100k"), ("C10", "10nF"), sel="JP4")
    ingresso(b, 152.4, "I2C_SDA", "SDA_EXT", "3V3_SW", ("R14", "100"), "D3", ("R13", "4k7"))
    ingresso(b, 180.34, "I2C_SCL", "SCL_EXT", "3V3_SW", ("R16", "100"), "D4", ("R15", "4k7"))
    ingresso(b, 208.28, "SOIL_ADC", "SOIL_EXT", "3V3_SW", ("R17", "1k"), "D5", None, ("C11", "100nF"), down=("R21", "1M"))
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
    sig = {"J1-3": "VPAN_ADC", "J1-5": "I2C_SDA", "J1-6": "I2C_SCL", "J1-7": "SOIL_ADC", "J1-8": "RAIN", "J1-10": "SENS_EN", "J1-11": "GPIO11",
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
    block("5. RADIO LoRa RFM95W 868 MHz  (modulo saldato)", 203.2, 100.33, 299.72, 172.72)
    cx, cy = 233.68, 123.19
    place("RF_Module:RFM95W-868S2", "U6", "RFM95W-868S2", cx, cy, fp="WeatherStation:HOPERF_RFM9XW_SMD_HandSolder", ds=RIF + "rfm95w_datasheet.pdf",
          ref_at=(-10.16, -11.6, "left"), val_at=(-10.16, 14.4, "right"), fields={"MPN": "HopeRF RFM95W-868S2 (dell'utente, foto in docs/SX1276/)", "Nota": "MAI trasmettere senza antenna"})
    for n, s in ((14, "LORA_DIO0"), (6, "LORA_RST"), (5, "LORA_NSS"), (4, "LORA_SCK"), (2, "LORA_MISO"), (3, "LORA_MOSI")):
        x, y = P("U6", n); d = 12.7 if n == 14 else -12.7
        wire((x, y), (x + d, y)); label(s, x + d, y, "left" if n == 14 else "right")
    for n in (7, 11, 12, 15, 16):
        nc("U6", n)
    power("3V3", *P("U6", 13))
    wire(P("U6", 1), P("U6", 8), P("U6", 10)); power("GND", *P("U6", 8))
    # antenna: rete a pi greco, poi bivio con una sola resistenza da 0 ohm montata
    ya = P("U6", 9)[1]
    SC("C30", "NM", 252.73, ya + 3.81, dnp=True); SR("R47", "0R", 259.08, ya, 90, mpn="ponticello 0 ohm"); SC("C31", "NM", 265.43, ya + 3.81, dnp=True)
    wire(P("U6", 9), P("C30", 1), P("R47", 1)); wire(P("R47", 2), P("C31", 1), (273.05, ya)); label("RF_ANT", 246.38, ya); label("RF_OUT", 266.7, ya)
    for c in ("C30", "C31"):
        power("GND", *P(c, 2))
    for r, j, v, y, fp, ds, mpn, no, net in (
            ("R48", "J27", "U.FL", ya - 5.08, "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical", "ufl_hirose_datasheet.pdf", "Hirose U.FL-R-SMT-1(01)", False, "RF_UFL"),
            ("R49", "J28", "SMA", ya + 15.24, "Connector_Coaxial:SMA_Amphenol_901-143_Horizontal", "sma_amphenol_901-143_drawing.pdf", "Amphenol RF 901-143 (SMA femmina a 90 gradi, fori passanti)", True, "RF_SMA")):
        SR(r, "0R", 279.4, y, 90, dnp=no, mpn="ponticello 0 ohm", fp="WeatherStation:R_0805_2012Metric_HandSolder_Bivio")
        wire((273.05, ya), (273.05, y), P(r, 1))
        place("Connector:Conn_Coaxial", j, v, 292.1, y, fp=fp, ds=DSH + ds, ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), dnp=no,
              fields={"MPN": mpn, "Nota": "J27 con R48 oppure J28 con R49, mai tutti e due"})
        wire(P(r, 2), P(j, 1)); label(net, P(r, 2)[0], y); power("GND", *P(j, 2))
    yr = 146.05
    CP("C4", "220uF", 213.36, yr + 3.81, FP_C220, "elettrolitico 220uF 10V bassa perdita (es. serie Nichicon UKL)")
    C("C6", "100nF", 226.06, yr + 3.81)
    wire(P("C6", 1), P("C4", 1), (208.28, yr)); power("3V3", 208.28, yr)
    power("GND", *P("C4", 2)); power("GND", *P("C6", 2))
    text("C6 accanto al pin 13 di U6.\nSempre alimentata: sleep via software.", 205.74, 162.56)
    text("Montare R48 per l'U.FL (default)\noppure R49 per la SMA.", 252.73, 137.16)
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


def gelo():
    block("11. BLOCCO DELLA CARICA SOTTO 0 C  (alimentato dal pannello, NTC sulla cella)", 412.75, 219.71, 580.39, 297.18)
    y = 243.84
    # partitori: NTC, soglia fredda, soglia calda/corto, tensione del pannello
    for x, top, tv, bot, bv, net in ((424.18, "R39", "9k1", "R40", "8k2", "REF_C"), (441.96, "R42", "100k", "R43", "7k5", "REF_H"), (459.74, "R27", "100k", "R28", "12k", "VPAN_ADC")):
        SR(top, tv, x, y); SR(bot, bv, x, y + 7.62); wire(P(top, 2), P(bot, 1)); power("GND", *P(bot, 2)); stub("VPS", top, 1, 0, -2.54, "right")
        m = P(bot, 1)
        if net != "VPAN_ADC":
            wire(m, (x + 13.97, m[1])); label(net, x + 13.97, m[1], "left")
    SC("C25", "100nF", 471.17, 251.46); power("GND", *P("C25", 2)); c = P("C25", 1); wire(P("R28", 1), c, (c[0], c[1] - 10.16)); label("VPAN_ADC", c[0], c[1] - 10.16)
    SR("R38", "33k", 431.8, 270.51); stub("VPS", "R38", 1, 0, -2.54, "right")
    SC("C28", "100nF", 444.5, 278.13); power("GND", *P("C28", 2))
    place("Connector_Generic:Conn_01x02", "J26", "NTC 10k", 422.91, 274.32, 0, "y", fp="Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", ref_at=(0, -4.4, "center"), val_at=(0, 6.35, "center"),
          fields={"MPN": "JST PH B2B-PH-K-S; sensore Vishay NTCLE100E3103GB0 (10k 2%, B 3977)", "Nota": "passo 2,0: non accoppiabile con J10 (passo 2,5)",
                  "Da_confermare": "NTC acquistata: 10k a 25 C, B25/85 = 3977"})
    wire(P("J26", 1), P("R38", 2), P("C28", 1), (459.74, 274.32)); label("NTC_T", 459.74, 274.32, "left")
    a = P("J26", 2); wire(a, (a[0], a[1] + 5.08)); power("GND", a[0], a[1] + 5.08)
    place("WeatherStation:LM2903B", "U5", "LM2903B", 508.0, 257.81, fp="Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", ds=DSH + "lm393_lm2903_ti_datasheet.pdf",
          ref_at=(-6.35, -14.2, "center"), val_at=(5.08, -14.2, "center"), fields={"MPN": "LM2903BIDR (SOIC-8, -40..125 C)", "Nota": "non LM393: garantito solo da 0 a 70 C"})
    power("GND", *P("U5", 4))
    v8 = P("U5", 8); wire(v8, (486.41, v8[1])); label("VPS", 486.41, v8[1]); flag(486.41, v8[1], 8)
    stub("REF_C", "U5", 3, -7.62); stub("NTC_T", "U5", 2, -7.62); stub("NTC_T", "U5", 5, -7.62); stub("REF_H", "U5", 6, -7.62)
    SC("C29", "100nF", 486.41, 278.13); power("GND", *P("C29", 2)); stub("VPS", "C29", 1, 0, -2.54, "right")
    # uscita: entrambi i comparatori liberi = carica permessa
    o1, o2 = P("U5", 1), P("U5", 7)
    SR("R45", "100k", 530.86, o1[1] - 3.81); stub("VPS", "R45", 1, 0, -2.54, "right")
    wire(o1, P("R45", 2)); wire(o2, (530.86, o2[1]), P("R45", 2))
    SR("R46", "100k", 542.29, o1[1], 90); wire(P("R45", 2), P("R46", 1)); label("CHG_OK", 530.86, o2[1])
    place("Transistor_BJT:MMBT3904", "Q11", "MMBT3904", 554.99, o1[1], fp=FP_SOT, ds=DSH + "mmbt3904_diodes_datasheet.pdf", ref_at=(5.08, -1.27, "left"), val_at=(5.08, 1.27, "left"),
          fields={"MPN": "MMBT3904 (Diodes Inc.)", "Nota": "1 = B, 2 = E, 3 = C"})
    wire(P("R46", 2), P("Q11", 1)); power("GND", *P("Q11", 2))
    c = P("Q11", 3)
    place("Device:R", "R37", "22k", c[0], 238.76, fp=FP_R0805, fields={"MPN": "SMD spesso 1% 0805"}, ref_at=(-2.03, -1.27, "right"), val_at=(-2.03, 1.27, "right")); wire(P("R37", 2), c); stub("PG", "R37", 1, 0, -2.54, "right")
    place("Jumper:Jumper_2_Open", "JP9", "SENZA BLOCCO GELO", 568.96, 245.11, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_at=(0, -5.6, "center"),
          val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02", "Nota": "aperto (default) = blocco attivo; chiuso = carica sempre permessa"})
    wire(P("JP9", 1), (c[0], 245.11)); j = P("JP9", 2); wire(j, (j[0], j[1] + 5.08)); power("GND", j[0], j[1] + 5.08)
    SR("R41", "68k", 511.81, 281.94, 90); stub("REF_C", "R41", 1, -7.62); stub("CHG_OK", "R41", 2, 8.89)
    SR("R44", "2M2", 511.81, 289.56, 90); stub("NTC_T", "R44", 1, -7.62); stub("CHG_OK", "R44", 2, 8.89)
    text("Blocca sotto circa 2 C, riprende sopra circa 4 C.\nBlocca anche sopra 60 C, con NTC staccata o in\ncorto. Il blocco apre Q10: il caricatore resta senza\ningresso, quindi si ferma anche una carica in corso.", 527.05, 283.21)


def misure():
    TP("TP6", "BAT_N", 420.37, 208.28); stub("BAT_N", "TP6", 1, 10.16)
    TP("TP7", "P_N", 441.96, 208.28); stub("P_N", "TP7", 1, 10.16)
    TP("TP8", "VPV", 420.37, 113.03); stub("VPV", "TP8", 1, 10.16)
    R("R51", "1k", 35.56, 60.96, dnp=True); power("VBAT", *P("R51", 1)); power("GND", *P("R51", 2))


def write_project():
    """Progetto con regole di scheda: spec 04, piu' severe dei minimi JLCPCB."""
    cls = lambda name, track, prio, clr=0.25, via=(0.8, 0.4): {"name": name, "clearance": clr, "track_width": track, "via_diameter": via[0], "via_drill": via[1],
                                               "microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_width": 0.3, "diff_pair_gap": 0.25,
                                               "priority": prio, "wire_width": 6, "bus_width": 12, "line_style": 0,
                                               "schematic_color": "rgba(0, 0, 0, 0.000)", "pcb_color": "rgba(0, 0, 0, 0.000)"}
    power_nets = ["GND", "3V3", "3V3_SW", "VBAT", "/LDO_OUT"]
    potenza = ["/PV_P", "/VPS", "/VPV", "/BUCK_D", "/BUCK_SW", "/CSP", "/CHG_OUT", "/POW", "/BAT_P", "/BAT_N", "/BAT_M", "/P_N", "/VBAT_IN"]
    pro = {"board": {"design_settings": {
               "defaults": {"silk_text_size_h": 1.0, "silk_text_size_v": 1.0, "silk_text_thickness": 0.15},
               "rules": {"min_clearance": 0.25, "min_track_width": 0.3, "min_via_diameter": 0.7, "min_via_annular_width": 0.2,
                         "min_through_hole_diameter": 0.3, "min_copper_edge_clearance": 0.5, "min_hole_clearance": 0.25,
                         "min_hole_to_hole": 0.45, "min_text_height": 0.8, "min_text_thickness": 0.15, "min_silk_clearance": 0.0,
                         "min_resolved_spokes": 2, "min_connection": 0.0}}},
           "meta": {"filename": f"{PROJ}.kicad_pro", "version": 3},
           "net_settings": {"classes": [cls("Default", 0.4, 2147483647), cls("Power", 1.0, 1), cls("Potenza", 0.5, 0, 0.3, (1.0, 0.5))], "meta": {"version": 4},
                            "netclass_assignments": None, "netclass_patterns": [{"netclass": "Power", "pattern": n} for n in power_nets]
                                                 + [{"netclass": "Potenza", "pattern": n} for n in potenza]},
           "sheets": [[ROOT_UUID, "Root"]], "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
           "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []}, "text_variables": {}}
    (HW / f"{PROJ}.kicad_pro").write_text(json.dumps(pro, indent=2) + "\n", encoding="utf8", newline="\n")


def SR(ref, val, x, y, rot=0, big=False, dnp=False, mpn="SMD spesso 1%", fp=None):
    place("Device:R", ref, val, x, y, rot, fp=fp or (FP_R1206 if big else FP_R0805), dnp=dnp, fields={"MPN": f"{mpn} {'1206' if big else '0805'}"}, **(H if rot else V))


def SC(ref, val, x, y, big=False, dnp=False, volt="50V"):
    place("Device:C", ref, val, x, y, fp=FP_C1206 if big else FP_C0805, dnp=dnp, fields={"MPN": f"ceramico X7R {volt} {'1206' if big else '0805'}"}, **V)


def SOTD(sym, ref, x, y, mpn, ds, nota):
    """Diodo singolo SOT-23 verticale, catodo in alto."""
    place(f"WeatherStation:{sym}", ref, sym, x, y, 270, fp=FP_SOT, ds=DSH + ds, fields={"MPN": mpn, "Nota": nota}, **V)
    nc(ref, 2)


def stub(name, ref, pin, dx, dy=0, side=None):
    """Filo corto dal pin e nome della rete."""
    x, y = P(ref, pin)
    wire((x, y), (r2(x + dx), r2(y + dy)))
    label(name, r2(x + dx), r2(y + dy), side or ("left" if dx > 0 else "right"))


def morsetti():
    block("8. MORSETTI E NODO POW  (caricatore -> CH3 -> POW -> CH1 -> scheda; batteria <-> CH2)", 12.7, 236.22, 200.66, 284.48)
    y = 252.73
    f = {"MPN": "morsetto a vite passo 5,08 (tipo Phoenix MKDS 1,5)", "Da_confermare": "modello acquistato: controllo con stampa 1:1"}
    for ref, val, x, nets, nota in (("J19", "PANNELLO", 33.02, ("PV_P", "GND"), "1 = +, 2 = -"),):
        place("Connector:Screw_Terminal_01x02", ref, val, x, y, fp="WeatherStation:Morsetto_1x02_P5.08mm", ds=DSH + "phoenix_mkds_1.5_datasheet.pdf",
              ref_at=(0, -5.6, "center"), val_at=(0, -3.6, "center"), fields={**f, "Nota": nota})
        stub(nets[0], ref, 1, -10.16)
        if nets[1] == "GND":
            px, py = P(ref, 2); wire((px, py), (px, py + 2.54)); power("GND", px, py + 2.54)
        else:
            stub(nets[1], ref, 2, -10.16)
    place("Connector:Screw_Terminal_01x04", "J20", "INA3221", 99.06, y, fp="WeatherStation:Morsetto_1x04_P5.08mm", ds=DSH + "phoenix_mkds_1.5_datasheet.pdf",
          ref_at=(0, -7.6, "center"), val_at=(0, -5.6, "center"), fields={**f, "Nota": "1 = POW, 2 = CH1, 3 = CH2, 4 = CH3: stessi nomi del modulo CJMCU-3221"})
    for n, net in ((1, "POW"), (2, "VBAT_IN"), (3, "BAT_P"), (4, "CHG_OUT")):
        stub(net, "J20", n, -12.7)
    text("J20: 1 POW, 2 CH1 (scheda), 3 CH2 (batteria), 4 CH3 (caricatore).\n"
         "I pin GND del modulo accanto ai canali non si collegano.", 107.95, 247.65)
    TP("TP5", "POW", 127.0, 259.08); stub("POW", "TP5", 1, 10.16)
    R("R50", "1k", 182.88, 259.08, dnp=True); stub("POW", "R50", 1, 0, -2.54, "right"); power("GND", *P("R50", 2))
    text("R50, R51: carico di prova da 1 kohm, solo per il collaudo al banco.", 118.11, 279.4)
    y = 271.78
    for i, (ref, val, net) in enumerate((("JP5", "SENZA INA CH1", "VBAT_IN"), ("JP6", "SENZA INA CH2", "BAT_P"), ("JP7", "SENZA INA CH3", "CHG_OUT"))):
        x = 38.1 + 45.72 * i
        place("Jumper:Jumper_2_Open", ref, val, x, y, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_at=(0, -5.6, "center"),
              val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02", "Nota": "aperto (default) = corrente nello shunt; chiuso = canale scavalcato, solo senza INA3221"})
        stub("POW", ref, 1, -8.89); stub(net, ref, 2, 10.16)
    text("Senza modulo INA3221 si chiudono JP5, JP6 e JP7: la stazione funziona, senza misure di corrente.", 17.78, 278.13)


def caricatore():
    block("9. CARICATORE SOLARE CN3791  (buck 300 kHz, 4,2 V, 0,8 A)", 412.75, 15.24, 580.39, 133.35)
    y = 50.8
    # due P-MOSFET contrapposti: Q5 blocca il pannello invertito, Q10 stacca il caricatore (gelo). Gate comune PG.
    pm = dict(fp=FP_SOT, ds=DSH + "ao3401a_datasheet.pdf", ref_at=(0, -9.2, "center"), val_at=(0, -7.2, "center"))
    place("Transistor_FET:AO3401A", "Q5", "AO3401A", 430.53, y + 2.54, 90, fields={"MPN": "AO3401A", "Nota": "1 = G, 2 = S, 3 = D; pannello invertito = spento"}, **pm)
    place("Transistor_FET:AO3401A", "Q10", "AO3401A", 463.55, y + 2.54, 90, "y", fields={"MPN": "AO3401A", "Nota": "1 = G, 2 = S, 3 = D; aperto = carica bloccata"}, **pm)
    stub("PV_P", "Q5", 3, -10.16)
    place("Device:R", "R26", "100k", 439.42, y + 3.81, fp=FP_R0805, fields={"MPN": "SMD spesso 1% 0805"}, ref_at=(-2.03, -1.27, "right"), val_at=(-2.03, 1.27, "right"))
    SOTD("BZX84C10", "D8", 449.58, y + 3.81, "BZX84C10 (Diodes Inc.)", "bzx84c_diodes_datasheet.pdf", "limita VGS di Q5 e Q10 a 10 V; 1 = A, 3 = K")
    wire(P("Q5", 2), P("R26", 1), P("D8", 3), P("Q10", 2)); label("VPS", 441.96, y)
    g = P("Q5", 1); wire(g, P("R26", 2), P("D8", 1), P("Q10", 1)); wire(P("R26", 2), (439.42, 63.5)); label("PG", 439.42, 63.5)
    CP("C18", "100uF", 478.79, y + 3.81, "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", "elettrolitico 100uF 35V bassa ESR")
    place("Transistor_FET:AO3401A", "Q4", "AO3401A", 499.11, y + 2.54, 90, "y", fp=FP_SOT, ds=DSH + "ao3401a_datasheet.pdf", ref_at=(0, -9.2, "center"), val_at=(0, -7.2, "center"),
          fields={"MPN": "AO3401A", "Nota": "interruttore del buck; 1 = G, 2 = S, 3 = D"})
    wire(P("Q10", 3), (474.98, y), P("C18", 1), P("Q4", 2)); label("VPV", 469.9, y); flag(474.98, y, 5)
    power("GND", *P("C18", 2))
    p = P("Q4", 1); wire(p, (p[0], p[1] + 2.54)); label("DRV", p[0], p[1] + 2.54)
    sma = dict(fp=FP_SMA, ds=DSH + "stps2h100_datasheet.pdf")
    place("Device:D_Schottky", "D6", "STPS2H100A", 516.89, y, 0, "y", ref_at=(0, -4.4, "center"), val_at=(0, -2.6, "center"),
          fields={"MPN": "STPS2H100A (SMA)", "Nota": "blocca il ritorno dalla batteria di notte"}, **sma)
    wire(P("Q4", 3), P("D6", 2)); label("BUCK_D", 504.19, y)
    place("Device:D_Schottky", "D7", "STPS2H100A", 525.78, y + 3.81, 270, fields={"MPN": "STPS2H100A (SMA)", "Nota": "ricircolo"}, **V, **sma)
    power("GND", *P("D7", 2))
    place("Device:L", "L1", "47uH", 543.56, y, 90, fp="Inductor_SMD:L_12x12mm_H8mm", ds=DSH + "cdrh127_sumida_datasheet.pdf", ref_at=(0, -4.4, "center"), val_at=(0, -2.6, "center"),
          fields={"MPN": "Sumida CDRH127NP-470MC (Isat 3,6 A, 0,10 ohm)", "Da_confermare": "pezzo acquistato: schermato 12x12 mm, Isat >= 2 A"})
    wire(P("D6", 1), P("D7", 1), P("L1", 1)); label("BUCK_SW", 527.05, y)
    SR("R1", "0R15", 558.8, y, 90, True, mpn="shunt 1% 0,25 W")
    wire(P("L1", 2), P("R1", 1)); label("CSP", 548.64, y)
    CP("C22", "47uF", 567.69, y + 3.81, "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm", "elettrolitico 47uF 16V bassa perdita (es. serie Nichicon UKL)")
    SC("C23", "10uF", 567.69, 72.39, True, volt="25V"); power("GND", *P("C22", 2)); power("GND", *P("C23", 2))
    wire(P("R1", 2), P("C22", 1), (577.85, y), (577.85, 68.58), P("C23", 1)); label("CHG_OUT", 577.85, 66.04, "left")
    # rete RC di smorzamento, non montata
    SR("R33", "10", 525.78, 72.39, dnp=True, big=True); SC("C26", "1nF", 525.78, 80.01, dnp=True)
    wire(P("R33", 2), P("C26", 1)); stub("BUCK_SW", "R33", 1, -10.16); power("GND", *P("C26", 2))
    text("R33, C26 NON MONTATI:\nsmorzamento, solo se\nservono (oscillazioni).", 535.94, 70.0, 1.0)
    # controllore
    place("WeatherStation:CN3791", "U3", "CN3791", 494.03, 97.79, fp="WeatherStation:SSOP-10_3.9x4.9mm_P1.00mm_HandSolder", ds=DSH + "cn3791_en_datasheet.pdf",
          ref_at=(-8.89, -15.4, "center"), val_at=(6.35, -15.4, "center"), fields={"MPN": "CN3791 (SSOP-10, 4,2 V)"})
    x = 468.63
    v9, v1 = P("U3", 9), P("U3", 1)
    SC("C20", "100nF", x, r2((v9[1] + v1[1]) / 2))
    SC("C27", "100nF", 454.66, v9[1] + 3.81); power("GND", *P("C27", 2))
    SC("C19", "10uF", 444.5, v9[1] + 3.81, True); power("GND", *P("C19", 2))
    wire(v9, P("C20", 1), P("C27", 1), P("C19", 1), (436.88, v9[1])); label("VPV", 436.88, v9[1]); wire(v1, P("C20", 2))
    stub("MPPT", "U3", 6, -12.7)
    c5 = P("U3", 5)
    SR("R24", "120", x, c5[1] + 3.81); SC("C21", "220nF", x, c5[1] + 11.43)
    wire(c5, P("R24", 1)); wire(P("R24", 2), P("C21", 1)); power("GND", *P("C21", 2)); power("GND", *P("U3", 2))
    stub("DRV", "U3", 10, 8.89); stub("CSP", "U3", 8, 8.89); stub("CHG_OUT", "U3", 7, 11.43)
    for ref, val, n in (("D12", "ROSSO", 3), ("D13", "VERDE", 4)):
        cx, cy = P("U3", n)
        place("Device:LED", ref, val, cx + 20.32, cy, fp="LED_THT:LED_D3.0mm", ref_at=(0, -4.6, "center"), val_at=(0, -2.8, "center"),
              fields={"MPN": "LED 3 mm " + val.lower(), "Nota": "acceso = in carica" if n == 3 else "acceso = carica finita"})
        wire((cx, cy), P(ref, 1))
    a, b = P("D12", 2), P("D13", 2)
    place("Device:R", "R25", "2k2", a[0] + 5.08, a[1] - 3.81, fp=FP_R, fields={"MPN": "film metallico 1% 1/4W"}, **V)
    wire(b, (P("R25", 2)[0], b[1]), P("R25", 2)); wire(a, P("R25", 2)); stub("VPV", "R25", 1, 0, -2.54, "right")
    # punto di lavoro del pannello
    f = {"MPN": "film metallico 1% 1/4W", "Da_confermare": "dipende dal pannello: tabella in hardware/README.md"}
    place("Device:R", "R22", "36k", 424.18, 87.63, fp=FP_R, fields=f, **V)
    SR("R23", "10k", 424.18, 95.25); wire(P("R22", 2), P("R23", 1)); power("GND", *P("R23", 2)); stub("VPV", "R22", 1, 0, -2.54, "right")
    m = P("R23", 1); wire(m, (439.42, m[1])); label("MPPT", 439.42, m[1], "left")
    text("R22 imposta la tensione di lavoro del pannello: V = 1,205 x (1 + R22/10k) = 5,54 V.  \n"
         "R1 imposta la corrente: 0,12 V / 0,15 ohm = 0,8 A.  "
         "VPS e VPV sono alimentate solo dal pannello: di notte D6 blocca il ritorno dalla batteria.", 416.56, 126.37)


def protezione():
    block("10. PROTEZIONE CELLA E BATTERIA INVERTITA  (negativo: BAT_N, Q7, Q8, Q1, GND)", 412.75, 135.89, 580.39, 217.17)
    y = 193.04
    n = dict(fp=FP_SOT, ds=DSH + "ao3400a_datasheet.pdf")
    for ref, x, mir, nota in (("Q7", 466.09, None, "ferma la scarica"), ("Q8", 481.33, "y", "ferma la carica"), ("Q1", 520.7, "y", "batteria invertita")):
        place("Transistor_FET:AO3400A", ref, "AO3400A", x, y - 2.54, 270, mir, ref_at=(0, 6.0, "center"), val_at=(0, 8.0, "center"),
              fields={"MPN": "AO3400A", "Nota": nota + "; 1 = G, 2 = S, 3 = D"}, **n)
    wire(P("Q7", 3), P("Q8", 3)); label("BAT_M", 471.17, y)
    wire(P("Q8", 2), P("Q1", 3)); label("P_N", 502.92, y)
    g = P("Q1", 2); wire(g, (g[0], y + 2.54)); power("GND", g[0], y + 2.54)
    place("Battery_Management:DW01A", "U4", "DW01A", 473.71, 163.83, fp="Package_TO_SOT_SMD:SOT-23-6_Handsoldering", ds=DSH + "dw01a_hmsemi_datasheet.pdf",
          ref_at=(-5.08, -6.8, "center"), val_at=(3.81, -6.8, "center"), fields={"MPN": "DW01A (H&M Semi, SOT-23-6)", "Nota": "1 = OD, 2 = CS, 3 = OC, 4 = TD, 5 = VCC, 6 = GND"})
    nc("U4", 4)
    od, oc = P("U4", 1), P("U4", 3)
    for a, q in ((od, "Q7"), (oc, "Q8")):
        t = P(q, 1); wire(a, (a[0], 179.07), (t[0], 179.07), t)
    vcc, vss = P("U4", 5), P("U4", 6)
    y5 = vcc[1]
    SR("R31", "2k2", 421.64, y5, 90)
    SOTD("BAT54", "D10", 429.26, y5 + 3.81, "BAT54 (Diodes Inc. BAT54-7-F)", "bat54_diodes_datasheet.pdf", "primo stadio: batteria invertita; 1 = A, 3 = K")
    place("Device:R", "R36", "4k7", 438.15, y5, 90, fp=FP_R0805, fields={"MPN": "SMD spesso 1% 0805"}, ref_at=(0, -4.1, "center"), val_at=(0, -2.3, "center"))
    SOTD("BAT54", "D14", 444.5, y5 + 3.81, "BAT54 (Diodes Inc. BAT54-7-F)", "bat54_diodes_datasheet.pdf", "secondo stadio: tiene U4 sopra -0,3 V; 1 = A, 3 = K")
    SC("C24", "100nF", 449.58, y5 + 11.43)
    p = P("R31", 1); label("BAT_P", p[0], p[1] - 5.08); wire(p, (p[0], p[1] - 5.08))
    wire(P("R31", 2), P("D10", 3), P("R36", 1)); wire(P("R36", 2), P("D14", 3), (449.58, y5), (454.66, y5), vcc); wire((449.58, y5), P("C24", 1)); flag(454.66, y5, 6)
    b = P("C24", 2)[1]
    d = P("D10", 1); wire(d, P("D14", 1)); wire((444.5, d[1]), (444.5, b), P("C24", 2), (459.74, b), (459.74, vss[1]), vss); wire((459.74, b), (459.74, y))
    wire((430.53, y), (459.74, y), P("Q7", 2)); label("BAT_N", 430.53, y); flag(430.53, y, 7)
    SR("R32", "1k", 495.3, P("U4", 2)[1], 90); wire(P("U4", 2), P("R32", 1)); c = P("R32", 2); wire(c, (c[0], y))
    place("Jumper:Jumper_2_Open", "JP8", "SENZA PROT. CELLA", 481.33, 210.82, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_at=(0, -5.6, "center"),
          val_at=(0, -3.6, "center"), fields={"MPN": "strip 1x02", "Nota": "chiudere solo con cella gia' protetta: scavalca Q7 e Q8, non Q1"})
    stub("BAT_N", "JP8", 1, -8.89); stub("P_N", "JP8", 2, 8.89)
    # comando di Q1: acceso solo se la batteria e' presente e diritta
    place("Transistor_BJT:MMBT3906", "Q6", "MMBT3906", 542.29, 163.83, 0, "x", fp=FP_SOT, ds=DSH + "mmbt3906_diodes_datasheet.pdf", ref_at=(5.08, -1.27, "left"), val_at=(5.08, 1.27, "left"),
          fields={"MPN": "MMBT3906 (Diodes Inc.)", "Nota": "1 = B, 2 = E, 3 = C"})
    SR("R29", "2M2", 527.05, 163.83, 90); wire(P("R29", 2), P("Q6", 1)); stub("BAT_N", "R29", 1, -10.16)
    e, k = P("Q6", 2), P("Q6", 3)
    SOTD("BAT54", "D9", 565.15, 163.83, "BAT54 (Diodes Inc. BAT54-7-F)", "bat54_diodes_datasheet.pdf", "scarica subito il gate di Q1 se BAT_P crolla; 1 = A, 3 = K")
    d3, d1 = P("D9", 3), P("D9", 1)
    top, gy = 154.94, 177.8
    wire(e, (e[0], top), (d3[0], top), d3); wire((e[0], top), (534.67, top)); label("BAT_P", 534.67, top)
    SR("R30", "2M2", k[0], gy + 3.81); power("GND", *P("R30", 2))
    wire(k, (k[0], gy), P("R30", 1)); wire(d1, (d1[0], gy), (k[0], gy)); g = P("Q1", 1); wire((k[0], gy), (g[0], gy), g); label("INV_G", 524.51, gy)
    # spegnimento rapido: P_N oltre circa 3,4 V sopra il GND succede solo con batteria invertita (diritta: al piu' 2,3 V)
    place("Transistor_BJT:MMBT3904", "Q9", "MMBT3904", 571.5, 187.96, fp=FP_SOT, ds=DSH + "mmbt3904_diodes_datasheet.pdf", ref_at=(4.6, -1.27, "left"), val_at=(1.9, 11.4, "center"),
          fields={"MPN": "MMBT3904 (Diodes Inc.)", "Nota": "1 = B, 2 = E, 3 = C"})
    k = P("Q9", 3); wire(k, (k[0], gy), (d1[0], gy)); power("GND", *P("Q9", 2))
    SR("R34", "47k", 557.53, 187.96, 90); stub("P_N", "R34", 1, -5.08)
    SR("R35", "10k", 563.88, 191.77); wire(P("R34", 2), P("R35", 1), P("Q9", 1)); power("GND", *P("R35", 2))
    text("Q1 conduce solo se la cella tira la base di Q6\nsotto BAT_P, cioe' se e' presente e diritta.\n"
         "Invertita: BAT_N sale sopra BAT_P, Q6 spento,\nQ1 aperto anche col caricatore acceso.", 525.78, 201.93)


def main():
    alimentazione(); ramo_sensori(); ingressi(); devkit(); lora(); varie(); rj(); morsetti(); caricatore(); protezione(); gelo(); misure()
    text("NOTE\n"
         "1. Tutto saldabile a mano: foro passante e SMD con piedini esterni. Nessun 5 V.\n"
         "2. Sempre su 3V3: U1, radio, pull-up RAIN/BTN. Il resto e' su 3V3_SW.\n"
         "3. Moduli esterni: LED da rimuovere; AS5600 in modo 3,3 V; sonda terreno <= 3,3 V.\n"
         "4. Piedinature TO-92 dai datasheet citati nel README: altro produttore = ricontrollare.\n"
         "5. DA CONFERMARE: prese RJ (J11-J16), NTC (J26), antenna (R48/R49), F1, polarita' del cavo JST per J10,\n"
         "   morsetti a vite (J19, J20), pannello (R22), induttanza L1.", 205.74, 238.76)
    missing = {k for k in pinpos if not k[0].startswith("#")} - used_pins
    assert not missing, missing
    emit_wires()
    sch = ["kicad_sch", ["version", "20250114"], ["generator", Q("gen_schema")], ["generator_version", Q("9.0")], ["uuid", Q(ROOT_UUID)],
           ["paper", Q("User"), 594, 345],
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
