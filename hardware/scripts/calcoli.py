"""Calcoli di verifica dello schema. I valori assunti (non da datasheet) sono marcati ASSUNTO."""
from math import log

print("== Filtro ANEMO (soglie VIL 0,25 VDD / VIH 0,75 VDD, datasheet ESP32-C6 Table 5-4)")
MPS_PER_HZ = 0.667   # config/parametri.yaml, da_confermare
for c in (10e-9, 100e-9):
    up = log(4) * 100e3 * 1.01 * c * 1.10      # salita da 0 a 0,75 VDD, tolleranze R +1% C +10%
    dn = log(4) * 1e3 * 1.01 * c * 1.10        # discesa da VDD a 0,25 VDD con reed chiuso
    print(f"  C={c*1e9:3.0f} nF: salita {up*1e3:6.2f} ms, discesa {dn*1e6:5.0f} us")
    for closed in (0.2, 0.5, 0.8):
        f = min((1 - closed) / up, closed / dn)
        print(f"     reed chiuso {closed:.0%} del giro: f max {f:6.1f} Hz = {f*MPS_PER_HZ:6.1f} m/s")
print(f"  60 m/s = {60/MPS_PER_HZ:.0f} Hz")

up = log(4) * 45e3 * 10e-9
print(f"  pull-up interno (45k tipici, D-020), 10 nF: salita {up*1e3:.2f} ms; reed chiuso 80% del giro: f max {.2/up:.0f} Hz = {.2/up*MPS_PER_HZ:.0f} m/s")

print("== Caduta sull'alimentazione con batteria a 3,3 V")
r = {"shunt INA CH1": .100, "F1 (ASSUNTO)": .30, "Q1 a VGS 3,3 V (tip. 0,033 a 3,0 V, raddoppiata per prudenza)": .066, "cavi e contatti (ASSUNTO)": .10}
R = sum(r.values()); print("  serie:", r, f"= {R:.3f} ohm")
MCU = .038           # WROOM-1, CPU 160 MHz, periferiche attive
for name, i_tx in (("+13 dBm RFO", .029), ("+17 dBm PA_BOOST", .090), ("+20 dBm PA_BOOST", .120)):
    i = i_tx + MCU
    vin = 3.3 - i * R
    print(f"  TX {name:17s} I={i*1e3:3.0f} mA  VIN={vin:.2f}  3V3 tip={min(3.3, vin-.178*i/.25):.2f}  3V3 peggiore={min(3.3, vin-.35*i/.25):.2f} V"
          f"  batteria minima per 3,0 V (peggiore)={3.0+i*(R+.35/.25):.2f} V")
i = .158
p = (4.2 - 3.3) * i
print(f"== MCP1700: picco {i*1e3:.0f} mA su 250 ammessi; P={p*1e3:.0f} mW a 4,2 V, salto termico {p*92:.0f} K (92 K/W) se continuo")

print("== Interruttore 3V3_SW")
ib = (3.3 - .75 - .1) / 4.7e3 - .75 / 10e3
load = 1e-3 + 6.5e-3 + .45e-3 + 2 * 3.3 / 4.7e3 + 5e-3
print(f"  IB(Q3)={ib*1e3:.2f} mA, carico stimato {load*1e3:.1f} mA (sonda 5 mA ASSUNTA), beta forzato {load/ib:.0f} contro hFE min 100")

print("== Corrente di riposo vista dalla batteria (uA: tipica, peggiore a 25 C)")
q = [("ESP32-C6 deep sleep", 7, 7), ("SX1276 sleep", .2, 1), ("MCP1700 Iq", 1.6, 4),
     ("Q2+Q3 spenti", .05, .1), ("1N4148 D2+D4 in inversa", .01, .05), ("Q1 gate", 0, .1),
     ("C1+C4+C17 perdita (ASSUNTO 1; serie bassa perdita 0,002CV)", 1, 6), ("INA3221 IN+/IN- CH1+CH2 a VS spenta (ASSUNTO)", 0.5, 1),
     ("CN3791 senza sole", 9, 30), ("protezione cella 18650 (ASSUNTO)", 3, 6)]
for n, a, b in q:
    print(f"  {n:56s} {a:6.2f} {b:6.2f}")
pcb = q[2:7]
print(f"  {'TOTALE':56s} {sum(x[1] for x in q):6.1f} {sum(x[2] for x in q):6.1f}  (limite 80)")
print(f"  di cui componenti del PCB: {sum(x[1] for x in pcb):.1f} / {sum(x[2] for x in pcb):.1f}")
print(f"  reed fermo chiuso: RAIN +{3.3/48e3*1e6:.0f} uA; ANEMO 0 con pull-up interno spento, +{3.3/101e3*1e6:.0f} uA solo con R10 montata e JP4 su 3V3 fisso")

print("== Morsetti e piste di potenza (D-036)")
P_PAN, V_PAN = 4.0, 6.0                              # config/parametri.yaml, da_confermare
i_mpp = P_PAN / V_PAN
i_sc = 1.10 * i_mpp                                  # ASSUNTO: corrente di corto circa 10% oltre il punto di massima potenza
voc = 1.25 * V_PAN                                   # ASSUNTO: tensione a vuoto circa 1,25 volte la nominale; col freddo sale ancora
i_ch = P_PAN * .90 / 3.0                             # ASSUNTO: rendimento 90%, batteria scarica a 3,0 V: caso peggiore
print(f"  pannello: {i_mpp:.2f} A al punto di lavoro, {i_sc:.2f} A in corto, a vuoto circa {voc:.1f} V (+15% a freddo: {voc*1.15:.1f} V); limiti: CN3791 28 V, INA3221 26 V")
print(f"  carica: fino a {i_ch:.2f} A; scheda: 0,16 A di picco; F1 limita la sola scheda (Ihold 1,0 A, Itrip 1,8 A)")
RQ = .000498                                         # ohm per quadro, rame 35 um a 25 C
def ipc(w_mm, dt):                                   # IPC-2221, strato esterno, 35 um
    return .048 * dt ** .44 * (w_mm / .0254 * 1.378) ** .725
for w in (1.0, 2.0):
    print(f"  pista {w:.0f} mm: {RQ/w*1e3:.2f} mohm/mm, {ipc(w, 10):.1f} A per +10 K, {ipc(w, 20):.1f} A per +20 K")
for n, i, l in (("pannello e caricatore, 60 mm", i_sc, 60), ("caricatore-batteria, 60 mm", i_ch, 60), ("batteria-scheda e ritorno, 260 mm", .158, 260)):
    print(f"  {n}: {i:.2f} A, caduta {i*RQ/2*l*1e3:.0f} mV, {i*i*RQ/2*l*1e3:.0f} mW")
print(f"  shunt 100 mohm a {i_ch:.2f} A: {i_ch*.1*1e3:.0f} mV (fondo scala INA3221 163,8 mV = 1,64 A), {i_ch**2*.1*1e3:.0f} mW")
