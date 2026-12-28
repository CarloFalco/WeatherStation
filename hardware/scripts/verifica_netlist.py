"""Esporta la netlist e la confronta con le tabelle di docs/spec/01-elettronica.md.

Le tabelle sono lette dalla spec, non ricopiate qui. Controlla anche che i pin di ogni simbolo
esistano come piazzole nel footprint assegnato. Uscita 1 se c'e' anche una sola differenza.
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
        check(fn.split("/")[0].replace("IO", "") == n, f"U1 {p}: simbolo '{fn}', spec '{n}'")
pinout = {r[0]: r[1] for r in table("## Pinout stazione")}
check(len(pinout) == 13, f"tabella pinout: {len(pinout)} righe")
for gpio, sig in pinout.items():
    check(at("U1", hdr[gpio][0]) == sig, f"GPIO{gpio}: atteso {sig}, trovato {at('U1', hdr[gpio][0])}")
check(at("U1", hdr["11"][0]) == "GPIO11" and ("J18", "2") in members["GPIO11"], "GPIO11 non arriva a J18")
for n in ("4", "5", "8", "9", "15", "12", "13", "16", "17", "5V", "RST", "NC"):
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

# 4. valori e topologia prescritti (spec 01, D-008, D-009, D-012: ANEMO 10 nF)
for a, b, kind, val in (("RAIN", "3V3", "R", "47k"), ("ANEMO", "3V3", "R", "100k"), ("BTN_RESET", "3V3", "R", "47k"),
                        ("RAIN", "RAIN_EXT", "R", "1k"), ("ANEMO", "ANEMO_EXT", "R", "1k"), ("I2C_SDA", "3V3_SW", "R", "4k7"),
                        ("I2C_SCL", "3V3_SW", "R", "4k7"), ("RAIN", "GND", "C", "100nF"), ("ANEMO", "GND", "C", "10nF"),
                        ("BTN_RESET", "GND", "C", "100nF"), ("LDO_OUT", "3V3", "JP", "JP_PWR")):
    f = link(a, b, kind)
    check(len(f) == 1 and value[f[0]] == val, f"{a}-{b}: atteso un {kind} {val}, trovato {[(x, value[x]) for x in f]}")
base, coll, pbase = at("Q2", 2), at("Q2", 3), at("Q3", 2)
for a, b, val in (("SENS_EN", base, "10k"), (base, "GND", "100k"), (coll, pbase, "4k7"), (pbase, "3V3", "10k")):
    f = link(a, b)
    check(len(f) == 1 and value[f[0]] == val, f"interruttore: {a}-{b} atteso {val}, trovato {f}")
check(at("Q2", 1) == "GND" and at("Q3", 1) == "3V3" and at("Q3", 3) == "3V3_SW", "emettitori/collettori Q2-Q3")
check([at("U2", i) for i in (1, 2, 3)] == ["GND", "VBAT", "LDO_OUT"], "piedinatura U2 (1=GND 2=VIN 3=VOUT)")
check(at("Q1", 2) == at("J10", 2) == "BAT_N" and at("Q1", 3) == "GND" and link(at("Q1", 1), "VBAT"), "Q1 G/D/S")
check(link(at("J10", 1), "VBAT", "F"), "F1 non e' tra J10.1 e VBAT")
for s, rail in (("RAIN_EXT", "3V3"), ("ANEMO_EXT", "3V3"), ("SDA_EXT", "3V3_SW"), ("SCL_EXT", "3V3_SW"), ("SOIL_EXT", "3V3_SW")):
    d = [r for r in comp if r.startswith("D") and s in two(r)]
    check(sorted(two(r) for r in d) == sorted([(rail, s), (s, "GND")]), f"diodi ESD su {s}: {[two(r) for r in d]}")
check(two("D11") == ("3V3_SW", "GND"), "D11: catodo su 3V3_SW")
for tp, n in (("TP1", "VBAT"), ("TP2", "3V3"), ("TP3", "3V3_SW"), ("TP4", "GND")):
    check(at(tp, 1) == n, f"{tp} non su {n}")
on3v3 = {r for r, _ in members["3V3"]}
check(not on3v3 & {"J11", "J12", "J13", "J14"}, "sensori sul 3V3 fisso")
check(not any("5V" in n and not n.startswith("unconnected") for n in members), "rete 5 V presente")
check(sum(r.startswith("H") for r in comp) == 4 or HW.joinpath(f"{PROJ}.kicad_sch").read_text(encoding="utf8").count("MountingHole_3.2mm_M3") >= 4, "fori M3")

# 5. pin del simbolo = piazzole del footprint, solo THT
for ref, c in comp.items():
    lib, name = c.findtext("footprint", ":").split(":")
    path = (HW / "lib" if lib == "WeatherStation" else SHARE / "footprints") / f"{lib}.pretty" / f"{name}.kicad_mod"
    if not path.exists():
        check(False, f"{ref}: footprint {lib}:{name} inesistente"); continue
    pads = getall(parse(path.read_text(encoding="utf8")), "pad")
    nums = {str(p[1]) for p in pads} - {""}
    pins = {p for r, p in net if r == ref}
    check(nums == pins, f"{ref}: pin {sorted(pins ^ nums)} diversi tra simbolo e {name}")
    check(all(p[2] in ("thru_hole", "np_thru_hole") for p in pads), f"{ref}: {name} non e' THT")

print(f"componenti {len(comp)}, reti {len(members)}, controlli {checks}, errori {len(errors)}")
for e in errors:
    print("ERRORE:", e)
sys.exit(bool(errors))
