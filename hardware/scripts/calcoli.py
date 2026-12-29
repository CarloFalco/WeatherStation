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
r = {"shunt INA CH2 e CH1": .200, "F1 (ASSUNTO)": .30, "Q7, Q8, Q1 (AO3400A, max a VGS 2,5 V)": 3*.048, "cavi e contatti (ASSUNTO)": .10}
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
     ("Q2+Q3 spenti", .05, .1), ("BAV99 D1 e D2 in inversa (30 nA a 25 V max tip.)", .01, .06), ("comando di Q1: R29 + R30", 2*3.7/2.2, 2*4.2/2.2),
     ("Q1, Q7, Q8 gate", 0, .3), ("DW01A", 3, 6),
     ("C1+C4+C17+C22 perdita (ASSUNTO 1,2; serie bassa perdita 0,002CV)", 1.2, 7.5), ("INA3221 IN+/IN- CH1+CH2 a VS spenta (ASSUNTO)", 0.5, 1),
     ("CN3791 pin BAT e CSP senza sole", 9, 15), ("D6 e D7 STPS2H100A in inversa a 4,2 V", .08, 2),
     ("protezione interna della cella, se presente (ASSUNTO)", 3, 6)]
for n, a, b in q:
    print(f"  {n:56s} {a:6.2f} {b:6.2f}")
pcb = [x for x in q if not x[0].startswith(("ESP32", "SX1276", "INA3221", "protezione interna"))]
print(f"  {'TOTALE':56s} {sum(x[1] for x in q):6.1f} {sum(x[2] for x in q):6.1f}  (limite 80)")
print(f"  di cui componenti del PCB, caricatore e protezione compresi: {sum(x[1] for x in pcb):.1f} / {sum(x[2] for x in pcb):.1f}")
print(f"  reed fermo chiuso: RAIN +{3.3/48e3*1e6:.0f} uA; ANEMO 0 con pull-up interno spento, +{3.3/101e3*1e6:.0f} uA solo con R10 montata e JP4 su 3V3 fisso")

print("== Caricatore CN3791 (D-044)")
P_PAN, VMP, VBAT, F_SW, FMIN = 4.0, 6.0, 4.2, 300e3, 240e3        # pannello da config/parametri.yaml, da_confermare
RCS, R22, R23, L, DCR = .15, 36e3, 10e3, 47e-6, .10
VF, RDS, RQ5 = .70, .060, .060                                    # STPS2H100A a 0,8 A e 25 C (max, fig. 12); AO3401A a VGS 4,5 V (max)
ich = .120 / RCS
print(f"  corrente: 120 mV / {RCS} = {ich:.2f} A ({.110/RCS/1.01:.2f}-{.130/RCS/.99:.2f}); precarica 17,5% = {ich*.175*1e3:.0f} mA; fine carica 16% = {ich*.16*1e3:.0f} mA; R1 dissipa {ich**2*RCS*1e3:.0f} mW")
vm = 1.205 * (1 + R22 / R23)
lo, hi = 1.18 * (1 + R22 * .99 / (R23 * 1.01)), 1.23 * (1 + R22 * 1.01 / (R23 * .99))
print(f"  tensione di lavoro del pannello: {vm:.2f} V ({lo:.2f}-{hi:.2f}); a 28 V il pin MPPT vede {28*R23/(R22+R23):.2f} V (max 6,5)")


def vmin(vb, i):          # tensione minima all'ingresso con duty massimo 94%
    drop = i * (RCS + DCR + .2)
    return (vb + drop + VF) / .94 - VF + i * RDS + VF + i * RQ5


for vb, i in ((3.7, ich), (4.0, ich), (4.2, ich), (4.2, .4), (4.2, .13)):
    print(f"  per caricare a {i:.2f} A con cella a {vb} V servono {vmin(vb, i):.2f} V dal pannello (margine {vm-vmin(vb, i):+.2f} V sul punto di lavoro)")
for t in (0, 25, 50, 60):
    k = 1 - .0035 * (t - 25)                                      # ASSUNTO: -0,35%/K sulla tensione di massima potenza
    print(f"  cella solare a {t} C: massima potenza a circa {VMP*k:.2f} V, a vuoto {1.25*VMP*k:.2f} V")
for vin in (5.5, 8.6):
    d = (VBAT + VF) / (vin - VF + VF)
    il = lambda f: VBAT * (1 - VBAT / vin) / (f * L)
    print(f"  induttanza a {vin} V: ondulazione {il(F_SW)*1e3:.0f} mA ({il(FMIN)*1e3/.8:.0f} con f minima e L -20%), picco {ich+il(FMIN)/.8/2:.2f} A")
print(f"  L minima da datasheet: 5 x (8,6 - 3,0) = {5*(8.6-3):.0f} uH; 0,3 x ICH di ondulazione: {VBAT*(1-VBAT/8.6)/(F_SW*.3*ich)*1e6:.0f} uH; scelta 47 uH, Isat 3,6 A")
d = (4.0 + VF) / vm
pq, pd6, pd7, pl = ich**2 * RDS * 1.3 * d, VF * ich * d, VF * ich * (1 - d), ich**2 * DCR
pq5 = (ich * 4.0 / vm)**2 * RQ5
tot = pq + pd6 + pd7 + pl + pq5 + ich**2 * RCS + .001 * vm
print(f"  perdite a 0,8 A, 4,0 V: Q4 {pq*1e3:.0f}, D6 {pd6*1e3:.0f}, D7 {pd7*1e3:.0f}, L1 {pl*1e3:.0f}, Q5 {pq5*1e3:.0f} mW; totale {tot:.2f} W, rendimento {ich*4/(ich*4+tot):.0%} (senza perdite di commutazione)")
eta = ich * 4 / (ich * 4 + tot) - .02
print(f"  con {P_PAN} W di pannello la carica e' limitata dal pannello a circa {P_PAN*vm/VMP*eta/3.7:.2f} A")
print("== VPAN_ADC (GPIO4)")
K = 1 + 100 / 12
print(f"  rapporto {K:.3f}; 28 V -> {28/K:.2f} V, 8,6 V -> {8.6/K*1e3:.0f} mV, 5,5 V -> {5.5/K*1e3:.0f} mV; R interna {100*12/112:.1f} kohm con 100 nF")
tr = (1 - 1 / K) * .02
print(f"  tolleranza partitore (1%): +/-{tr:.1%}; ADC calibrato ATTEN3 +/-23 mV = +/-{23e-3*K:.2f} V; ATTEN0 (fino a 1000 mV = {K:.1f} V) +/-12 mV = +/-{12e-3*K:.2f} V")
print(f"  a chip spento con 8,6 V: al piu' {8.6/100e3*1e6:.0f} uA nel pin; con 28 V {28/100e3*1e6:.0f} uA; assorbimento dalla batteria: zero (D6 blocca)")
print("== Protezione cella DW01A con 2 AO3400A")
for lab, v, rr in (("tipica", .150, 2 * .029), ("minima", .120, 2 * .048)):
    print(f"  soglia di sovracorrente {lab}: {v/rr:.1f} A")
print(f"  errore sulla soglia di sovraccarica per R31 = 1k: {6e-6*1e3*1e3:.0f} mV; inversione: {(4.2-.35)/1e3*1e3:.1f} mA in D10")
print("== Piste di potenza")
RQ = .000498                                         # ohm per quadro, rame 35 um a 25 C
def ipc(w_mm, dt):                                   # IPC-2221, strato esterno, 35 um
    return .048 * dt ** .44 * (w_mm / .0254 * 1.378) ** .725
print(f"  pista 2 mm: {RQ/2*1e3:.2f} mohm/mm, {ipc(2, 10):.1f} A per +10 K; shunt INA 100 mohm a 0,8 A: 80 mV su 163,8")
