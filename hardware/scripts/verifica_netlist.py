"""Esporta la netlist e la confronta con le tabelle di docs/spec/01-elettronica.md.

Le tabelle sono lette dalla spec, non ricopiate qui. Controlla anche che i pin di ogni simbolo
esistano come piazzole nel footprint assegnato. Uscita 1 se c'e' anche una sola differenza.
I pin attesi derivano dalla spec e dai datasheet citati nel README.
Uso: python hardware/scripts/verifica_netlist.py
"""
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from kicad_env import CLI, HW, PROJ, SHARE
from sexp import parse, getall

SPEC = (HW.parent / "docs/spec/01-elettronica.md").read_text(encoding="utf8")
errors, checks = [], 0


def check(ok, msg):
    global checks
    checks += 1
    if not ok:
        errors.append(msg)


def table(title):
    body = SPEC.split(title, 1)[1]
    rows = []
    for ln in body.splitlines()[1:]:
        if ln.startswith("|"):
            rows.append([c.strip() for c in ln.strip("|").split("|")])
        elif rows:
            break
    return [r for r in rows[1:] if not set("".join(r)) <= set("-")]


tmp = Path(tempfile.mkdtemp()) / "net.xml"
subprocess.run([str(CLI), "sch", "export", "netlist", "--format", "kicadxml", "-o", str(tmp), str(HW / f"{PROJ}.kicad_sch")],
               check=True, capture_output=True)
root = ET.parse(tmp).getroot()
comp = {c.get("ref"): c for c in root.iter("comp")}
value = {r: c.findtext("value") for r, c in comp.items()}
net, members = {}, {}
for n in root.iter("net"):
    name = n.get("name").lstrip("/")
    for nd in n.iter("node"):
        net[(nd.get("ref"), nd.get("pin"))] = name
        members.setdefault(name, []).append((nd.get("ref"), nd.get("pin")))
at = lambda ref, pin: net.get((ref, str(pin)), "?")
is_nc = lambda ref, pin: at(ref, pin).startswith("unconnected-")


def two(ref):
    return at(ref, 1), at(ref, 2)


def link(a, b, kind="R"):
    """Componenti a 2 pin (R, C, D...) tra le reti a e b."""
    return [r for r in comp if re.fullmatch(kind + r"\d+", r) and {at(r, 1), at(r, 2)} == {a, b}]


# 1. header della scheda e pinout
hdr = {}
for j in ("J1", "J3"):
    names = [x.strip() for x in re.search(rf"^- {j}: (.+)$", SPEC, re.M).group(1).split(",")]
    check(len(names) == 16, f"{j}: {len(names)} pin nella spec")
    for i, n in enumerate(names, 1):
        hdr.setdefault(n, []).append(f"{j}-{i}")
pinfn = {nd.get("pin"): nd.get("pinfunction", "") for nd in root.iter("node") if nd.get("ref") == "U1"}
for n, pins in hdr.items():
    for p in pins:
        fn = re.sub(r"_\d+$|_J[13]-\d+$", "", pinfn.get(p, "?"))
        check(fn.split("_")[0].replace("IO", "") == n, f"U1 {p}: simbolo '{fn}', spec '{n}'")
pinout = {r[0]: r[1] for r in table("## Pinout stazione")}
check(len(pinout) == 14, f"tabella pinout: {len(pinout)} righe")
for gpio, sig in pinout.items():
    check(at("U1", hdr[gpio][0]) == sig, f"GPIO{gpio}: atteso {sig}, trovato {at('U1', hdr[gpio][0])}")
check(at("U1", hdr["11"][0]) == "GPIO11" and ("J18", "2") in members["GPIO11"], "GPIO11 non arriva a J18")
for n in ("5", "8", "9", "15", "12", "13", "16", "17", "5V", "RST", "NC"):
    for p in hdr[n]:
        check(is_nc("U1", p), f"U1 {p} ({n}) dovrebbe essere libero, e' su {at('U1', p)}")
check(at("U1", "J1-1") == "3V3", "U1 3V3")
for p in hdr["GND"]:
    check(at("U1", p) == "GND", f"U1 {p} non a GND")

# 2. connettori RJ
RJ = {"BME280": "J11", "INA3221": "J12", "AS5600": "J13", "SOIL": "J14", "RAIN": "J15", "ANEMO": "J16"}
SERIE = {"SCL": ("I2C_SCL", "SCL_EXT"), "SDA": ("I2C_SDA", "SDA_EXT"), "SOIL_ADC": ("SOIL_ADC", "SOIL_EXT"),
         "RAIN": ("RAIN", "RAIN_EXT"), "ANEMO": ("ANEMO", "ANEMO_EXT")}
JP = {"RAIN": "JP2", "ANEMO": "JP3"}
seen = set()
for row in table("## Connettori RJ"):
    for name in (x.strip() for x in row[0].split(",")):
        ref = RJ[name]; seen.add(name)
        check(name[:4] in value[ref] or name in ("SOIL", "RAIN", "ANEMO"), f"{ref}: valore {value[ref]}")
        check(is_nc(ref, 1) and is_nc(ref, 6), f"{ref}: pin 1/6 collegati")
        for pin, want in zip((2, 3, 4, 5), row[1:5]):
            got = at(ref, pin)
            if want == "-":
                check(is_nc(ref, pin), f"{ref}.{pin}: atteso libero, trovato {got}")
            elif want == "GND*":
                check(got == f"{name}_P{pin}" and got == at(JP[name], {2: 1, 3: 3}[pin]), f"{ref}.{pin}: {got} non arriva a {JP[name]}")
            elif want in SERIE:
                mcu, ext = SERIE[want]
                check(got == ext and len(link(mcu, ext)) == 1, f"{ref}.{pin}: atteso {want} via R serie, trovato {got}")
            else:
                check(got == want, f"{ref}.{pin}: atteso {want}, trovato {got}")
check(seen == set(RJ), f"connettori nella spec: {seen}")
for s, jp in JP.items():
    check(at(jp, 2) == "GND", f"{jp}.2 non a GND")

# 3. modulo LoRa
lora = re.search(r"^1 GND, 2 DIO0.*$", SPEC, re.M).group(0).rstrip(".")
LN = {"GND": "GND", "3V3": "3V3", "RESET": "LORA_RST"}
for item in lora.split(","):
    n, f = item.split()
    check(at("J17", n) == LN.get(f, "LORA_" + f), f"J17.{n}: atteso {f}, trovato {at('J17', n)}")

# 4. tabella "Ingressi a impulsi" della spec: pull-up, serie, filtro
dnp = {r for r, c in comp.items() if any(p.get("name") == "dnp" for p in c.iter("property"))}
one = lambda a, b, kind, val, msg: check((f := link(a, b, kind)) and len(f) == 1 and value[f[0]] == val, f"{msg}: atteso un {kind} {val} tra {a} e {b}, trovato {[(x, value[x]) for x in f]}")
rows_in = {r[0]: r[1:] for r in table("## Ingressi a impulsi")}
check(set(rows_in) == {"RAIN", "ANEMO", "BTN_RESET"}, f"tabella ingressi: righe {set(rows_in)}")
for sig, (pull, filt) in rows_in.items():
    cap = re.search(r"(\d+) nF", filt)
    check(bool(cap), f"{sig}: filtro non riconosciuto nella spec: {filt}")
    if cap:
        one(sig, "GND", "C", cap.group(1) + "nF", f"filtro {sig}")
    if m := re.search(r"(\d+)k in serie", filt):
        one(sig, f"{sig}_EXT", "R", m.group(1) + "k", f"serie {sig}")
    if m := re.match(r"(\d+)k verso 3V3 fisso", pull):
        one(sig, "3V3", "R", m.group(1) + "k", f"pull-up {sig}")
    else:
        m = re.search(r"(\d+)k NON montata, con jumper (JP\d+) per scegliere 3V3 fisso o 3V3_SW", pull)
        check(bool(m), f"{sig}: pull-up non riconosciuto nella spec: {pull}")
        if m:
            jp = m.group(2)
            f = link(sig, at(jp, 2))
            check(len(f) == 1 and value[f[0]] == m.group(1) + "k" and f[0] in dnp, f"{sig}: R {m.group(1)}k verso {jp} assente o senza DNP: {f}")
            check([at(jp, 1), at(jp, 3)] == ["3V3", "3V3_SW"], f"{jp}: poli {at(jp, 1)}, {at(jp, 3)}")
            check(not link(sig, "3V3") and not link(sig, "3V3_SW"), f"{sig}: pull-up fisso presente")
check("1 Mohm verso GND" in SPEC, "spec: 1 Mohm su SOIL_ADC non trovato")
one("SOIL_ADC", "GND", "R", "1M", "SOIL_ADC")

# 5. progetto atteso per intero, scritto a mano: valori, DNP e nodi di ogni rete. Niente di piu', niente di meno.
VAL = {}
for refs, v in (("R2 R5 R23 R34", "10k"), ("R3 R10 R18 R19 R20 R26 R27", "100k"), ("R4 R13 R15", "4k7"), ("R8 R12", "47k"), ("R9 R11 R17 R31 R32", "1k"),
                ("R14 R16", "100"), ("R21", "1M"), ("R1", "0R15"), ("R22", "36k"), ("R24", "120"), ("R25", "2k2"), ("R28", "12k"), ("R29 R30", "2M2"), ("R33", "10"),
                ("C1 C7 C17 C19 C23", "10uF"), ("C2 C3", "1uF"), ("C4", "220uF"), ("C10", "10nF"), ("C18", "100uF"), ("C21", "220nF"), ("C22", "47uF"), ("C26", "1nF"),
                ("C5 C6 C8 C9 C11 C12 C13 C14 C15 C16 C20 C24 C25 C27", "100nF"), ("D1 D2 D3 D4 D5", "BAV99"), ("D6 D7", "STPS2H100A"), ("D8", "BZX84C10"),
                ("D9 D10", "BAT54"), ("D11", "SA5.0A"), ("D12", "ROSSO"), ("D13", "VERDE"), ("L1", "47uH"),
                ("Q1 Q7 Q8", "AO3400A"), ("Q2", "2N3904"), ("Q3", "PN2907A"), ("Q4 Q5", "AO3401A"), ("Q6", "MMBT3906"), ("Q9", "MMBT3904"),
                ("U1", "ESP32-C6-DevKitC-1"), ("U2", "MCP1700-3302E/TO"), ("U3", "CN3791"), ("U4", "DW01A"),
                ("F1", "PTC 1A MF-RHT100"), ("J10", "BATTERIA JST-XH"), ("J19", "PANNELLO"), ("J20", "INA3221"), ("J24", "BATTERIA"),
                ("JP5", "SENZA INA CH1"), ("JP6", "SENZA INA CH2"), ("JP7", "SENZA INA CH3"), ("JP8", "SENZA PROT. CELLA"),
                ("J11", "BME280"), ("J12", "INA3221"), ("J13", "AS5600 (DIR. VENTO)"),
                ("J14", "SONDA TERRENO"), ("J15", "PLUVIOMETRO"), ("J16", "ANEMOMETRO"), ("J17", "LoRa SX1276"), ("J18", "ESPANSIONE"),
                ("JP1", "JP_PWR"), ("JP2", "GND RAIN"), ("JP3", "GND ANEMO"), ("JP4", "PULL-UP ANEMO"), ("SW1", "RESET CONFIG 3 s"),
                ("TP1", "VBAT"), ("TP2", "3V3"), ("TP3", "3V3_SW"), ("TP4", "GND"), ("TP5", "POW"), ("H1 H2 H3 H4", "M3")):
    VAL.update({r: v for r in refs.split()})
check(set(comp) == set(VAL), f"componenti in piu' o in meno: {sorted(set(comp) ^ set(VAL))}")
for r in comp:
    check(value[r] == VAL.get(r), f"{r}: valore {value[r]}, atteso {VAL.get(r)}")
check(dnp == {"R10", "R33", "C26"}, f"componenti non montati: {sorted(dnp)}, attesi R10, R33, C26")
NETS = {
    # pannello e caricatore
    "PV_P": "J19.1 Q5.3", "Net-(Q5-G)": "Q5.1 R26.1 D8.1", "MPPT": "R22.2 R23.1 U3.6", "VPAN_ADC": "R27.2 R28.1 C25.1 U1.J1-3",
    "VPV": "Q5.2 D8.3 C18.1 C19.1 C27.1 Q4.2 U3.9 C20.1 R22.1 R25.1 R27.1", "Net-(U3-VG)": "U3.1 C20.2", "Net-(U3-COM)": "U3.5 R24.1", "Net-(C21-Pad1)": "R24.2 C21.1",
    "DRV": "U3.10 Q4.1", "BUCK_D": "Q4.3 D6.2", "BUCK_SW": "D6.1 D7.1 L1.1 R33.1", "CSP": "L1.2 R1.1 U3.8", "Net-(C26-Pad1)": "R33.2 C26.1",
    "CHG_OUT": "R1.2 C22.1 C23.1 U3.7 J20.4 JP7.2", "Net-(D12-K)": "D12.1 U3.3", "Net-(D13-K)": "D13.1 U3.4", "Net-(D12-A)": "D12.2 D13.2 R25.2",
    # nodo comune, batteria, protezioni
    "POW": "J20.1 JP5.1 JP6.1 JP7.1 TP5.1 Q6.2 D9.3", "BAT_P": "J24.1 J10.1 J20.3 JP6.2 R31.1", "VBAT_IN": "J20.2 JP5.2 F1.1",
    "BAT_N": "J24.2 J10.2 Q7.2 U4.6 C24.2 D10.1 R29.1 JP8.1", "BAT_M": "Q7.3 Q8.3", "P_N": "Q8.2 Q1.3 R32.2 JP8.2 R34.1",
    "Net-(U4-VCC)": "R31.2 D10.3 C24.1 U4.5", "Net-(U4-CS)": "U4.2 R32.1", "Net-(Q7-G)": "U4.1 Q7.1", "Net-(Q8-G)": "U4.3 Q8.1",
    "Net-(Q6-B)": "R29.2 Q6.1", "INV_G": "Q6.3 R30.1 D9.1 Q1.1 Q9.3", "Net-(Q9-B)": "R34.2 Q9.1",
    "VBAT": "F1.2 TP1.1 C1.1 C2.1 U2.2", "LDO_OUT": "U2.3 C3.1 JP1.1",
    "3V3": "JP1.2 TP2.1 U1.J1-1 C17.1 C5.1 R5.1 Q3.1 R8.1 JP4.1 R12.1 D1.2 D2.2 J17.8 C4.1 C6.1 R18.1 J18.4",
    "3V3_SW": "Q3.3 TP3.1 C7.1 C8.1 D11.1 JP4.3 R13.1 R15.1 D3.2 D4.2 D5.2 J11.5 J12.5 J13.5 J14.5 C13.1 C14.1 C15.1 C16.1 J18.3",
    "GND": "J19.2 Q1.2 Q9.2 R26.2 C18.2 C19.2 C27.2 D7.2 C22.2 C23.2 C26.2 U3.2 C21.2 R23.2 R28.2 C25.2 R30.2 "
           "U2.1 C1.2 C2.2 C3.2 C4.2 C5.2 C6.2 C7.2 C8.2 C9.2 C10.2 C11.2 C12.2 C13.2 C14.2 C15.2 C16.2 C17.2 R3.2 Q2.1 D11.2 "
           "D1.1 D2.1 D3.1 D4.1 D5.1 R19.2 R20.2 R21.2 SW1.2 TP4.1 J11.2 J12.2 J13.2 J14.2 J17.1 J18.1 JP2.2 JP3.2 U1.J1-15 U1.J3-1 U1.J3-12 U1.J3-15",
    "SENS_EN": "U1.J1-10 R2.1", "Net-(Q2-B)": "R2.2 R3.1 Q2.2", "Net-(Q2-C)": "Q2.3 R4.1", "Net-(Q3-B)": "R4.2 R5.2 Q3.2",
    "RAIN": "U1.J1-8 R8.2 C9.1 R9.1", "RAIN_EXT": "R9.2 D1.3 J15.4", "RAIN_P2": "J15.2 JP2.1", "RAIN_P3": "J15.3 JP2.3",
    "ANEMO": "U1.J1-13 R10.2 C10.1 R11.1", "ANEMO_EXT": "R11.2 D2.3 J16.4", "ANEMO_P2": "J16.2 JP3.1", "ANEMO_P3": "J16.3 JP3.3",
    "Net-(JP4-C)": "JP4.2 R10.1", "BTN_RESET": "U1.J1-12 R12.2 C12.1 SW1.1",
    "I2C_SDA": "U1.J1-5 R13.2 R14.1", "SDA_EXT": "R14.2 D3.3 J11.4 J12.4 J13.4",
    "I2C_SCL": "U1.J1-6 R15.2 R16.1", "SCL_EXT": "R16.2 D4.3 J11.3 J12.3 J13.3",
    "SOIL_ADC": "U1.J1-7 R21.1 C11.1 R17.1", "SOIL_EXT": "R17.2 D5.3 J14.3",
    "LORA_DIO0": "U1.J3-5 J17.2", "LORA_RST": "U1.J3-6 J17.3", "LORA_SCK": "U1.J3-7 J17.5 R19.1", "LORA_MISO": "U1.J3-8 J17.6",
    "LORA_MOSI": "U1.J3-9 J17.7 R20.1", "LORA_NSS": "U1.J3-10 J17.4 R18.2", "GPIO11": "U1.J1-11 J18.2"}
# le reti senza nome si confrontano per contenuto: il nome automatico puo' cambiare
real = {frozenset(f"{r}.{p}" for r, p in m): n for n, m in members.items() if not n.startswith("unconnected-")}
for n, nodes in NETS.items():
    want = frozenset(nodes.split())
    got = frozenset(f"{r}.{p}" for r, p in members.get(n, []))
    if n.startswith("Net-("):
        check(want in real, f"rete {n}: nodi attesi {sorted(want)} non trovati")
    else:
        check(got == want, f"rete {n}: mancano {sorted(want - got)}, estranei {sorted(got - want)}")
# il negativo della batteria raggiunge il GND solo attraverso Q7, Q8 e Q1; il pannello non tocca la batteria
touch = lambda a, b: sorted(r for r in comp if {a, b} <= {n for (c, _), n in net.items() if c == r})
for a, b, ok in (("BAT_N", "GND", []), ("BAT_N", "P_N", ["JP8"]), ("BAT_M", "GND", []), ("P_N", "GND", ["Q1"]), ("BAT_P", "GND", []), ("PV_P", "POW", []),
                 ("PV_P", "BAT_P", []), ("VPV", "CHG_OUT", ["U3"]), ("VPV", "POW", []), ("BUCK_D", "BUCK_SW", ["D6"]), ("POW", "3V3", [])):
    check(touch(a, b) == ok, f"componenti tra {a} e {b}: {touch(a, b)}, attesi {ok}")
for r_, p_ in (("J24", 2), ("J10", 2)):
    check(at(r_, p_) == "BAT_N", f"NEGATIVO BATTERIA {r_}.{p_} su {at(r_, p_)}: deve stare su BAT_N, mai sul GND")
# modulo CJMCU-3221: ordine dei fili al morsetto, uguale alla spec
m = re.search(r"INA3221 \((POW, CH1, CH2, CH3)\)", SPEC)
check(bool(m) and [at("J20", i) for i in (1, 2, 3, 4)] == ["POW", "VBAT_IN", "BAT_P", "CHG_OUT"], "J20: ordine POW, CH1, CH2, CH3")
check(len(real) == len(NETS), f"reti: {len(real)}, attese {len(NETS)}")

# 6. pin del simbolo = piazzole del footprint, solo THT
for ref, c in comp.items():
    lib, name = c.findtext("footprint", ":").split(":")
    path = (HW / "lib" if lib == "WeatherStation" else SHARE / "footprints") / f"{lib}.pretty" / f"{name}.kicad_mod"
    if not path.exists():
        check(False, f"{ref}: footprint {lib}:{name} inesistente"); continue
    pads = getall(parse(path.read_text(encoding="utf8")), "pad")
    nums = {str(p[1]) for p in pads} - {""}
    pins = {p for r, p in net if r == ref}
    check(nums == pins, f"{ref}: pin {sorted(pins ^ nums)} diversi tra simbolo e {name}")
    # PRD-02: niente piazzole nascoste sotto il corpo (QFN, SON, BGA, pad termici)
    check(not re.search(r"QFN|DFN|SON|BGA|LGA|-1EP|_EP\d", name), f"{ref}: {name} non e' saldabile con lo stagnatore")
    check(not re.search(r"_(0201|0402|0603)_", name), f"{ref}: {name} piu' piccolo di 0805")

print(f"componenti {len(comp)}, reti {len(members)}, controlli {checks}, errori {len(errors)}")
for e in errors:
    print("ERRORE:", e)
sys.exit(bool(errors))
