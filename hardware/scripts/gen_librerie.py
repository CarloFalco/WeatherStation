"""Genera le librerie locali: lib/WeatherStation.kicad_sym e lib/WeatherStation.pretty/.

Fonti delle quote: docs/riferimenti/esp32-c6-devkitc-1_dimensions_v1.2.pdf,
hardware/datasheet/rj25_wayconn_mjea-660x1_drawing.pdf (via libreria KiCad Connector_RJ).
"""
import copy
from kicad_env import HW, SHARE
from sexp import Q, parse, dump, get, getall

LIB = HW / "lib/WeatherStation.kicad_sym"
PRETTY = HW / "lib/WeatherStation.pretty"

# Ordine dei pin: schema DevKitC-1 v1.4 e v1.2, foglio 2, riquadro "Pin Header"
J1 = ["3V3", "RST", "IO4", "IO5", "IO6", "IO7", "IO0", "IO1", "IO8", "IO10", "IO11", "IO2", "IO3", "5V", "GND", "NC"]
J3 = ["GND", "IO16_TX", "IO17_RX", "IO15", "IO23", "IO22", "IO21", "IO20", "IO19", "IO18", "IO9", "GND", "IO13", "IO12", "GND", "NC"]
LORA = [("GND", "power_in"), ("DIO0", "output"), ("RESET", "input"), ("NSS", "input"),
        ("SCK", "input"), ("MISO", "tri_state"), ("MOSI", "input"), ("3V3", "power_in")]


def eff(size=1.27, hide=False, just=None):
    e = ["effects", ["font", ["size", size, size]]]
    if just:
        e.append(["justify", *just.split()])
    if hide:
        e.append(["hide", "yes"])
    return e


def prop(k, v, x, y, hide=False):
    return ["property", Q(k), Q(v), ["at", float(x), float(y), 0], eff(hide=hide)]


def pin(etype, name, num, x, y, ang, length=2.54):
    return ["pin", etype, "line", ["at", float(x), float(y), ang], ["length", length],
            ["name", Q(name), eff()], ["number", Q(num), eff(1.0)]]


def rect(x0, y0, x1, y1):
    return ["rectangle", ["start", float(x0), float(y0)], ["end", float(x1), float(y1)],
            ["stroke", ["width", 0.254], ["type", "default"]], ["fill", ["type", "background"]]]


def symbol(name, ref, fp, ds, descr, box, pins, texts=()):
    x0, y0, x1, y1 = box
    return ["symbol", Q(name), ["pin_names", ["offset", 1.016]], ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"],
            prop("Reference", ref, 0, y0 + 2.54), prop("Value", name, 0, y1 - 2.54),
            prop("Footprint", fp, 0, 0, True), prop("Datasheet", ds, 0, 0, True), prop("Description", descr, 0, 0, True),
            ["symbol", Q(name + "_0_1"), rect(*box)] + [["text", Q(t), ["at", x, y, 0], eff(s)] for t, x, y, s in texts],
            ["symbol", Q(name + "_1_1"), *pins]]


def etype(n):
    if n in ("3V3", "GND"):
        return "power_in"
    if n == "NC":
        return "no_connect"
    if n == "5V":
        return "passive"
    return "input" if n == "RST" else "bidirectional"


def poly(*pts, fill="none"):
    return ["polyline", ["pts", *[["xy", float(x), float(y)] for x, y in pts]], ["stroke", ["width", 0.254], ["type", "default"]], ["fill", ["type", fill]]]


def drawn(name, ref, fp, ds, descr, graphics, pins):
    """Simbolo con disegno proprio e nomi dei pin nascosti (numeri visibili)."""
    s = symbol(name, ref, fp, ds, descr, (0, 0, 0, 0), pins)
    s[2] = ["pin_names", ["offset", 1.016], ["hide", "yes"]]
    for u in getall(s, "symbol"):
        if u[1].endswith("_0_1"):
            u[2:] = graphics
    return s


def gen_semiconduttori():
    """SOT-23 con piedinatura presa dal datasheet del produttore scelto, non dai simboli di libreria:
    nel simbolo KiCad BAV99 i nomi dei pin 1 e 2 (K, A) sono scambiati rispetto al suo stesso disegno."""
    sot = "Package_TO_SOT_SMD:SOT-23_Handsoldering"
    dz = "hardware/datasheet/"
    bav = drawn("BAV99", "D", sot, dz + "bav99_diodes_datasheet.pdf", "Doppio diodo in serie: 1 = anodo A1, 2 = catodo K2, 3 = comune (K1 A2)",
                [poly((-1.27, 2.54), (1.27, 2.54), (0, 5.08), (-1.27, 2.54), fill="outline"), poly((-1.27, 5.08), (1.27, 5.08)),
                 poly((-1.27, -5.08), (1.27, -5.08), (0, -2.54), (-1.27, -5.08), fill="outline"), poly((-1.27, -2.54), (1.27, -2.54)),
                 poly((0, -5.08), (0, 5.08)), poly((-2.54, 0), (0, 0))],
                [pin("passive", "A1", "1", 0, -7.62, 90), pin("passive", "K2", "2", 0, 7.62, 270), pin("passive", "K1A2", "3", -5.08, 0, 0)])

    def single(name, descr, ds, bar):
        return drawn(name, "D", sot, dz + ds, descr, [poly((1.27, 1.27), (1.27, -1.27), (-1.27, 0), (1.27, 1.27)), bar, poly((-1.27, 0), (1.27, 0))],
                     [pin("passive", "A", "1", 3.81, 0, 180), pin("no_connect", "NC", "2", 0, -3.81, 90, 1.27), pin("passive", "K", "3", -3.81, 0, 0)])
    bat = single("BAT54", "Schottky singolo SOT-23: 1 = A, 2 = NC, 3 = K", "bat54_diodes_datasheet.pdf",
                 poly((-1.905, 0.635), (-1.905, 1.27), (-1.27, 1.27), (-1.27, -1.27), (-0.635, -1.27), (-0.635, -0.635)))
    zen = single("BZX84C10", "Zener 10 V SOT-23: 1 = A, 2 = NC, 3 = K", "bzx84c_diodes_datasheet.pdf",
                 poly((-0.762, 1.27), (-1.27, 1.27), (-1.27, -1.27), (-1.778, -1.27)))
    left = [("VCC", "9", 10.16, "power_in"), ("VG", "1", 2.54, "passive"), ("MPPT", "6", -2.54, "input"), ("COM", "5", -7.62, "passive")]
    right = [("DRV", "10", 10.16, "output"), ("CSP", "8", 5.08, "input"), ("BAT", "7", 0, "input"), ("~{CHRG}", "3", -5.08, "open_collector"),
             ("~{DONE}", "4", -12.7, "open_collector")]
    cn = symbol("CN3791", "U", "WeatherStation:SSOP-10_3.9x4.9mm_P1.00mm_HandSolder", dz + "cn3791_en_datasheet.pdf", "Caricatore Li-ion 1S buck con inseguimento del punto di lavoro, SSOP-10",
                (-12.7, 13.97, 12.7, -16.51), [pin(t, n, k, -17.78, y, 0, 5.08) for n, k, y, t in left] + [pin(t, n, k, 17.78, y, 180, 5.08) for n, k, y, t in right]
                + [pin("power_in", "GND", "2", 0, -21.59, 90, 5.08)])
    return [bav, bat, zen, cn]


def power_symbol(name):
    lib = parse((SHARE / "symbols/power.kicad_sym").read_text(encoding="utf8"))
    s = copy.deepcopy(next(x for x in getall(lib, "symbol") if x[1] == "+3V3"))
    s[1] = Q(name)
    for p in getall(s, "property"):
        if p[1] == "Value":
            p[2] = Q(name)
        if p[1] == "Description":
            p[2] = Q(f"Rete di alimentazione {name}")
    for u in getall(s, "symbol"):
        u[1] = Q(u[1].replace("+3V3", name))
    return s


def gen_symbols():
    y = [19.05 - 2.54 * i for i in range(16)]
    pins = [pin(etype(n), n, f"J1-{i+1}", -25.4, y[i], 0, 7.62) for i, n in enumerate(J1)]
    pins += [pin(etype(n), n, f"J3-{i+1}", 25.4, y[i], 180, 7.62) for i, n in enumerate(J3)]
    dev = symbol("ESP32-C6-DevKitC-1", "U", "WeatherStation:ESP32-C6-DevKitC-1",
                 "docs/riferimenti/esp32-c6-devkitc-1_schematic_v1.4.pdf",
                 "Scheda Espressif ESP32-C6-DevKitC-1 su due strip femmina 1x16",
                 (-17.78, 21.59, 17.78, -21.59), pins)
    yl = [8.89 - 2.54 * i for i in range(8)]
    lora = symbol("LoRa_SX1276_8pin", "J", "WeatherStation:LoRa_SX1276_Header_1x08", "docs/riferimenti/sx1276_datasheet.pdf",
                  "Modulo breakout SX1276 868 MHz, header 8 pin (ordine scheda v1.0)", (-7.62, 11.43, 7.62, -11.43),
                  [pin(t, n, str(i + 1), -12.7, yl[i], 0, 5.08) for i, (n, t) in enumerate(LORA)])
    yr = [6.35 - 2.54 * i for i in range(6)]
    rj = symbol("RJ_6P6C", "J", "WeatherStation:RJ_6P6C_v1.0", "hardware/datasheet/rj25_wayconn_mjea-660x1_drawing.pdf",
                "Presa RJ 6 posizioni 6 contatti (RJ11/12/25), stessa foratura della scheda v1.0", (-5.08, 8.89, 5.08, -8.89),
                [pin("passive", f"P{i+1}", str(i + 1), -10.16, yr[i], 0, 5.08) for i in range(6)])
    lib = ["kicad_symbol_lib", ["version", "20241209"], ["generator", Q("gen_librerie")], ["generator_version", Q("9.0")],
           dev, lora, rj, *gen_semiconduttori(), *[power_symbol(n) for n in ("3V3", "3V3_SW", "VBAT")]]
    LIB.write_text(dump(lib) + "\n", encoding="utf8", newline="\n")


# ---------------------------------------------------------------- footprint
def line(x0, y0, x1, y1, layer, w):
    return ["fp_line", ["start", float(x0), float(y0)], ["end", float(x1), float(y1)],
            ["stroke", ["width", w], ["type", "solid"]], ["layer", Q(layer)]]


def box(x0, y0, x1, y1, layer, w):
    return ["fp_rect", ["start", float(x0), float(y0)], ["end", float(x1), float(y1)],
            ["stroke", ["width", w], ["type", "solid"]], ["fill", "no"], ["layer", Q(layer)]]


def text(t, x, y, layer, size=1.0, rot=0):
    return ["fp_text", "user", Q(t), ["at", float(x), float(y), rot], ["layer", Q(layer)],
            ["effects", ["font", ["size", size, size], ["thickness", round(size * 0.15, 3)]]]]


def fprop(k, v, x, y, layer, hide=False):
    p = ["property", Q(k), Q(v), ["at", float(x), float(y), 0], ["layer", Q(layer)]]
    if hide:
        p.append(["hide", "yes"])
    return p + [["effects", ["font", ["size", 1, 1], ["thickness", 0.15]]]]


def pad(num, x, y, size, drill, first=False):
    return ["pad", Q(num), "thru_hole", "rect" if first else "circle", ["at", float(x), float(y)], ["size", size, size],
            ["drill", drill], ["layers", Q("*.Cu"), Q("*.Mask")], ["remove_unused_layers", "no"]]


def footprint(name, descr, tags, body):
    fp = ["footprint", Q(name), ["version", "20241229"], ["generator", Q("gen_librerie")], ["generator_version", Q("9.0")],
          ["layer", Q("F.Cu")], ["descr", Q(descr)], ["tags", Q(tags)], *body]
    (PRETTY / f"{name}.kicad_mod").write_text(dump(fp) + "\n", encoding="utf8", newline="\n")


def gen_devkit():
    # Disegno quotato v1.2: PCB 25,40 x 51,80; file a 22,86; passo 2,54; ultimo pin a 12,125 dal bordo USB;
    # antenna larga 18,00 che SPORGE di 6,35 oltre il bordo superiore. Origine = J1 pin 1.
    P, W, H, ROW = 2.54, 25.40, 51.80, 22.86
    top = 15 * P + 12.125 - H
    bot = top + H
    l, r, cx = -1.27, ROW + 1.27, ROW / 2
    b = [fprop("Reference", "REF**", cx, 9, "F.SilkS"), fprop("Value", "ESP32-C6-DevKitC-1", cx, 28, "F.Fab"),
         fprop("Datasheet", "", 0, 0, "F.Fab", True), fprop("Description", "", 0, 0, "F.Fab", True), ["attr", "through_hole"]]
    # lato USB aperto: sta a filo del bordo della scheda
    b += [line(l - .11, top - .11, r + .11, top - .11, "F.SilkS", 0.12), line(l - .11, top - .11, l - .11, bot - .7, "F.SilkS", 0.12),
          line(r + .11, top - .11, r + .11, bot - .7, "F.SilkS", 0.12), box(l, top, r, bot, "F.Fab", 0.1),
          box(cx - 9, top - 6.35, cx + 9, top, "F.Fab", 0.1), box(cx - 9, top - 6.35, cx + 9, top, "Dwgs.User", 0.15),
          text("ANTENNA: NIENTE RAME", cx, top - 3.2, "Dwgs.User", 0.9),
          box(l - .5, top - 6.85, r + .5, bot + .75, "F.CrtYd", 0.05),
          text("TOGLIERE J5", cx, 18, "F.SilkS", 1.5),
          text("se JP1 e' chiuso", cx, 20.4, "F.SilkS"), text("UART", cx - 7.3, bot - 3, "F.SilkS"),
          text("USB", cx + 7.3, bot - 3, "F.SilkS"), text("${REFERENCE}", cx, 24, "F.Fab")]
    for i in range(16):
        b += [pad(f"J1-{i+1}", 0, i * P, 1.7, 1.0, i == 0), pad(f"J3-{i+1}", ROW, i * P, 1.7, 1.0, i == 0)]
        b += [text(J1[i].replace("IO", ""), 2.6, i * P, "F.SilkS"),
              text(J3[i].replace("IO", "").split("_")[0], ROW - 2.6, i * P, "F.SilkS")]
    pts = [(cx - 9, top - 6.35), (cx + 9, top - 6.35), (cx + 9, top), (cx - 9, top)]
    b.append(["zone", ["net", 0], ["net_name", Q("")], ["layers", Q("F.Cu"), Q("B.Cu")], ["name", Q("antenna_devkit")],
              ["hatch", "edge", 0.5], ["connect_pads", ["clearance", 0]], ["min_thickness", 0.25],
              ["keepout", ["tracks", "not_allowed"], ["vias", "not_allowed"], ["pads", "not_allowed"],
               ["copperpour", "not_allowed"], ["footprints", "allowed"]],
              ["fill", ["thermal_gap", 0.5], ["thermal_bridge_width", 0.5]],
              ["polygon", ["pts", *[["xy", float(x), float(y)] for x, y in pts]]]])
    b += [model("Connector_PinSocket_2.54mm.3dshapes/PinSocket_1x16_P2.54mm_Vertical.step", (x, 0, 0)) for x in (0, ROW)]
    footprint("ESP32-C6-DevKitC-1", "ESP32-C6-DevKitC-1 su 2 strip femmina 1x16 passo 2,54, file a 22,86 mm. Fonte: "
              "docs/riferimenti/esp32-c6-devkitc-1_dimensions_v1.2.pdf", "ESP32-C6 DevKitC", b)


def model(path, xyz=(0, 0, 0), rot=(0, 0, 0)):
    return ["model", Q("${KICAD10_3DMODEL_DIR}/" + path), ["offset", ["xyz", *map(float, xyz)]], ["scale", ["xyz", 1, 1, 1]], ["rotate", ["xyz", *rot]]]


def gen_lora():
    # Fila A: header 1x08 passo 2,54 (spec 01). Fila B: JST XH B8B-XH-A passo 2,50, come misurato sul PDF della v1.0.
    # Stesso numero di pin = stessa rete: se ne monta una sola. Quote del corpo XH: footprint KiCad JST_XH_B8B-XH-A.
    # VERSO: come sulla v1.0 (vettori di WeatherStationV2_PCB.pdf: pin 1 = GND in alto a y 60,21, pin 8 = 3V3 in basso a y 77,71,
    # tacche a sinistra a 2,40 mm dai pin, lato chiuso a 3,40 mm). E' l'opposto della numerazione JST: tacche in alto = pin 1 a DESTRA.
    # Le tacche guardano quindi la fila A. Girare il connettore scambia GND e 3V3 sul cavo v1.0.
    XB = 5.4
    b = [fprop("Reference", "REF**", -4.2, 8.89, "F.SilkS"), fprop("Value", "LoRa_SX1276_Header_1x08", 0, 24, "F.Fab"),
         fprop("Datasheet", "", 0, 0, "F.Fab", True), fprop("Description", "", 0, 0, "F.Fab", True), ["attr", "through_hole"],
         box(-1.33, -1.33, 1.33, 19.11, "F.SilkS", 0.12), box(-1.27, -1.27, 1.27, 19.05, "F.Fab", 0.1),
         box(XB - 2.46, -2.56, XB + 3.51, 20.06, "F.SilkS", 0.12), box(XB - 2.35, -2.45, XB + 3.4, 19.95, "F.Fab", 0.1),
         *[box(XB - 2.45, y0, XB - 1.7, y1, layer, 0.12) for layer in ("F.SilkS", "F.Fab") for y0, y1 in ((-2.55, -0.75), (0.75, 16.75), (18.25, 20.05))],
         text("LATO TACCHE XH", 2.1, 8.75, "F.SilkS", 1.0, 90),
         box(-1.8, -2.95, XB + 3.9, 20.45, "F.CrtYd", 0.05), text("${REFERENCE}", 0, 8.89, "F.Fab", 1.0, 90),
         text("2,54", 0, -2.4, "F.SilkS"), text("XH 2,50", XB + 0.5, -3.6, "F.SilkS")]
    for i, (n, _) in enumerate(LORA):
        b += [pad(str(i + 1), 0, i * 2.54, 1.7, 1.0, i == 0), pad(str(i + 1), XB, i * 2.5, 1.7, 1.0, i == 0),
              text(n, XB + 6.1, i * 2.5, "F.SilkS")]
    b.append(model("Connector_PinSocket_2.54mm.3dshapes/PinSocket_1x08_P2.54mm_Vertical.step"))
    footprint("LoRa_SX1276_Header_1x08", "Modulo LoRa 8 pin: strip 1x08 passo 2,54 oppure JST XH passo 2,50; DA CONFERMARE ingombro e ordine",
              "LoRa SX1276 header", b)


def gen_rj():
    src = SHARE / "footprints/Connector_RJ.pretty/RJ25_Wayconn_MJEA-660X1_Horizontal.kicad_mod"
    fp = parse(src.read_text(encoding="utf8"))
    fp[1] = Q("RJ_6P6C_v1.0")
    get(fp, "descr")[1] = Q("Presa RJ 6P6C 90 gradi, quote Wayconn MJEA-660X1 (hardware/datasheet/rj25_wayconn_mjea-660x1_drawing.pdf); "
                            "stessa foratura dei connettori della scheda v1.0. DA CONFERMARE sul pezzo reale")
    for p in getall(fp, "property"):
        if p[1] == "Value":
            p[2] = Q("RJ_6P6C_v1.0")
    # la presa sta a filo del bordo: la serigrafia si ferma prima (faccia a y = 10,84)
    out = []
    for x in fp:
        if isinstance(x, list) and x[0] == "fp_line" and get(x, "layer")[1] == "F.SilkS":
            ys = [get(x, k) for k in ("start", "end")]
            if all(float(q[2]) > 10.3 for q in ys):
                continue
            for q in ys:
                q[2] = str(min(float(q[2]), 10.2))
        out.append(x)
    fp[:] = out
    (PRETTY / "RJ_6P6C_v1.0.kicad_mod").write_text(dump(fp) + "\n", encoding="utf8", newline="\n")


def gen_tp():
    """Test point KiCad con il cerchio serigrafato piu' largo: 0,24 mm dalla piazzola (JLCPCB chiede 0,15)."""
    fp = parse((SHARE / "footprints/TestPoint.pretty/TestPoint_THTPad_D2.0mm_Drill1.0mm.kicad_mod").read_text(encoding="utf8"))
    name = "TestPoint_D2.0mm_Drill1.0mm"
    fp[1] = Q(name)
    for p in getall(fp, "property"):
        if p[1] == "Value":
            p[2] = Q(name)
    for c in getall(fp, "fp_circle"):
        if get(c, "layer")[1] == "F.SilkS":
            get(c, "end")[1:] = ["0", "1.3"]
    (PRETTY / f"{name}.kicad_mod").write_text(dump(fp) + "\n", encoding="utf8", newline="\n")


def gen_morsetto(n=2):
    """Morsetto Phoenix MKDS 1,5/n-5,08 della libreria KiCad, senza il triangolino di pin 1 (finirebbe sul bordo) e con i poli scambiati."""
    src = "TerminalBlock_Phoenix.pretty/TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal.kicad_mod".replace("-2-", f"-{n}-").replace("1x02", f"1x0{n}")
    fp = parse((SHARE / "footprints" / src).read_text(encoding="utf8"))
    name = f"Morsetto_1x0{n}_P5.08mm"
    fp[1] = Q(name)
    for p in getall(fp, "property"):
        if p[1] == "Value":
            p[2] = Q(name)
    for p in getall(fp, "pad"):      # guardando l'imbocco dei cavi il polo 1 e' a sinistra: sulla scheda si legge "+ -"
        p[1] = Q(str(n + 1 - int(p[1])))
    fp[:] = [x for x in fp if not (isinstance(x, list) and x[0] == "fp_poly" and get(x, "layer")[1] == "F.SilkS")]
    (PRETTY / f"{name}.kicad_mod").write_text(dump(fp) + "\n", encoding="utf8", newline="\n")


def gen_ssop10():
    """SSOP-10 passo 1,00 della libreria KiCad con piazzole allungate di 0,8 mm verso l'esterno: posto per la punta dello stagnatore."""
    fp = parse((SHARE / "footprints/Package_SO.pretty/SSOP-10_3.9x4.9mm_P1.00mm.kicad_mod").read_text(encoding="utf8"))
    name = "SSOP-10_3.9x4.9mm_P1.00mm_HandSolder"
    fp[1] = Q(name)
    for p in getall(fp, "property"):
        if p[1] == "Value":
            p[2] = Q(name)
    for p in getall(fp, "pad"):
        at, size = get(p, "at"), get(p, "size")
        x = float(at[1])
        at[1], size[1] = str(round(x + (0.4 if x > 0 else -0.4), 3)), str(round(float(size[1]) + 0.8, 3))
    for k in ("fp_line", "fp_rect", "fp_poly"):      # ingombro (courtyard) allargato della stessa misura
        for g in getall(fp, k):
            if get(g, "layer")[1] == "F.CrtYd":
                for q in [c for c in g if isinstance(c, list) and c[0] in ("start", "end")] + getall(get(g, "pts") or [], "xy"):
                    if abs(float(q[1])) > 3:
                        q[1] = str(round(float(q[1]) + (0.8 if float(q[1]) > 0 else -0.8), 3))
    (PRETTY / f"{name}.kicad_mod").write_text(dump(fp) + "\n", encoding="utf8", newline="\n")


if __name__ == "__main__":
    PRETTY.mkdir(parents=True, exist_ok=True)
    gen_symbols(); gen_devkit(); gen_lora(); gen_rj(); gen_tp(); gen_morsetto(2); gen_morsetto(4); gen_ssop10()
    print("librerie locali generate in", HW / "lib")
