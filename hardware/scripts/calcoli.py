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
     ("Q1, Q7, Q8 gate", 0, .3), ("DW01A", 3, 6), ("D10 e D14 BAT54 in inversa (2 uA max ciascuno a 25 V)", .2, 4),
     ("C1+C4+C17+C22 perdita (ASSUNTO 1,2; serie bassa perdita 0,002CV)", 1.2, 7.5), ("INA3221 IN+/IN- dei tre canali a VS spenta (ASSUNTO 0,5 per canale)", 1.5, 3),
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
print(f"  tolleranza partitore (1%): +/-{tr:.1%}; ADC calibrato ATTEN3 +/-40 mV = +/-{40e-3*K:.2f} V; ATTEN0 (fino a 1000 mV = {K:.1f} V) +/-12 mV = +/-{12e-3*K:.2f} V")
print(f"  a chip spento con 8,6 V: al piu' {8.6/100e3*1e6:.0f} uA nel pin; con 28 V {28/100e3*1e6:.0f} uA; assorbimento dalla batteria: zero (D6 blocca)")
print("== Protezione cella DW01A con 2 AO3400A")
for lab, v, rr in (("tipica", .150, 2 * .029), ("minima", .120, 2 * .048)):
    print(f"  soglia di sovracorrente {lab}: {v/rr:.1f} A")
RV = 6.9e3                                           # R31 + R36
print(f"  errore sulle soglie di tensione per R31 + R36 = 6k9: +{3e-6*RV*1e3:.0f} mV tipico, +{6e-6*RV*1e3:.0f} mV massimo; cella invertita a 4,2 V: {(4.2-.4)/2.2e3*1e3:.1f} mA in D10, {(.4-.25)/4.7e3*1e6:.0f} uA in D14")
print("== Comando di Q9: tensione di P_N che spegne Q1")
for lab, vbe in (("minima", .50), ("tipica", .60), ("massima", .75)):
    print(f"  soglia {lab}: {vbe*(1+47/10):.1f} V (batteria diritta: al piu' 4,62 - 2,3 = 2,3 V; invertita: almeno 4,2 + 2,3 = 6,5 V)")
print("== Blocco gelo (NTC 10k 2%, B 0,75%, resistenze 1%, offset 5 mV)")
import itertools
from calcoli_ntc import rntc
NOM = dict(R38=33e3, R39=9.1e3, R40=8.2e3, R41=68e3, R42=100e3, R43=7.5e3, R44=2.2e6, R45=100e3, R46=100e3)


def soglia(vps, r, caldo, permesso, r25=10e3, db=0, os=0):
    """Temperatura a cui il nodo NTC incrocia il riferimento, con l'uscita comune alta (permesso) o a 0,1 V (bloccato)."""
    def diff(t):
        rn = rntc(t, r25, db)
        g_n, i_n = 1 / r["R38"] + 1 / rn, vps / r["R38"]
        # nodi: NTC, REF_C, CHG_OK; CHG_OK imposto a 0,1 V se bloccato
        if permesso:
            ok = .5 * vps
            for _ in range(40):
                nt = (i_n + ok / r["R44"]) / (g_n + 1 / r["R44"])
                rc = (vps / r["R39"] + ok / r["R41"]) / (1 / r["R39"] + 1 / r["R40"] + 1 / r["R41"])
                ok = (vps / r["R45"] + .65 / r["R46"] + rc / r["R41"] + nt / r["R44"]) / (1 / r["R45"] + 1 / r["R46"] + 1 / r["R41"] + 1 / r["R44"])
        else:
            ok = .1
            nt = (i_n + ok / r["R44"]) / (g_n + 1 / r["R44"])
            rc = (vps / r["R39"] + ok / r["R41"]) / (1 / r["R39"] + 1 / r["R40"] + 1 / r["R41"])
        return nt - (vps * r["R43"] / (r["R42"] + r["R43"]) if caldo else rc) - os
    lo, hi = -40, 120
    for _ in range(40):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if diff(m) > 0 else (lo, m)
    return lo


CORNER = list(itertools.product((-1, 1), repeat=6))
for v in (4.5, 5.5, 28):
    out = []
    for caldo, ok in ((False, True), (False, False), (True, True), (True, False)):
        # il segno di ogni resistenza che peggiora il risultato si trova provando tutte le combinazioni dei componenti che contano
        k = ("R38", "R42", "R43") if caldo else ("R38", "R39", "R40")
        w = [soglia(v, {n: x * (1 + .01 * dict(zip(k, c[:3])).get(n, 0)) for n, x in NOM.items()}, caldo, ok, 10e3 * (1 + .02 * c[3]), .0075 * c[4], .005 * c[5]) for c in CORNER]
        out.append((soglia(v, NOM, caldo, ok), min(w), max(w)))
    print(f"  VPS {v:4.1f} V: " + "; ".join(f"{n} {a:.1f} C ({b:.1f}..{c:.1f})" for n, (a, b, c) in zip(("gelo blocca", "gelo riprende", "caldo blocca", "caldo riprende"), out)))
print(f"  corrente nella NTC a 28 V e 0 C: {28/(33e3+rntc(0))*1e6:.0f} uA; assorbimento del blocco a 5,5 V: circa {(5.5/17.3e3+5.5/107.5e3+5.5/112e3+5.5/62e3+.6e-3+5e-5+4.5/22e3)*1e3:.1f} mA, tutto dal pannello")
print("== Pannelli diversi (R22, L1, R25)")
for vmp, r22 in ((6, 36e3), (9, 59e3), (12, 82.5e3), (18, 127e3)):
    voc = 1.25 * vmp * (1 + .0035 * 45)                 # ASSUNTO: a vuoto 1,25 x Vmp a 25 C, cella a -20 C
    print(f"  {vmp:2d} V: a vuoto col gelo {voc:.1f} V; L >= 5 x (VCC - 3,0) = {5*(voc-3):.0f} uH; R25 2k2 dissipa {(voc-2)**2/2.2e3*1e3:.0f} mW, 4k7 {(voc-2)**2/4.7e3*1e3:.0f} mW")
print("== D6: STPS2H100A contro Schottky a bassa caduta (B340A)")
print(f"  guadagno col B340A: 0,3 V x 0,8 A = 0,24 W, circa {.24/(ich*4/eta):.0%} di raccolta in piu'; con cielo coperto (ASSUNTO 0,3 ore equivalenti) {.3*ich*1e3*.24/(ich*4/eta):.0f} mAh su {.3*ich*1e3:.0f}, consumo della stazione circa 6,5 mAh al giorno")
print("  costo: perdita inversa tipica 5 uA a 25 C (grafico del datasheet), ma il massimo garantito e' 500 uA: il limite di 80 uA a riposo non sarebbe dimostrabile. Scelta: STPS2H100A (1 uA max)")
print("== Linea a 50 ohm: guida coplanare con massa sotto (FR4)")
from math import pi, tanh, sqrt


def ell(k):                                          # integrale ellittico completo K(k), media aritmetico-geometrica
    a, b = 1.0, sqrt(1 - k * k)
    while abs(a - b) > 1e-12:
        a, b = (a + b) / 2, sqrt(a * b)
    return pi / 2 / a


def cpwg(w, g, h, er):
    k, k1 = w / (w + 2 * g), tanh(pi * w / 4 / h) / tanh(pi * (w + 2 * g) / 4 / h)
    q = ell(sqrt(1 - k * k)) / ell(k) * ell(k1) / ell(sqrt(1 - k1 * k1))
    ee = (1 + er * q) / (1 + q)
    return 60 * pi / sqrt(ee) / (ell(k) / ell(sqrt(1 - k * k)) + ell(k1) / ell(sqrt(1 - k1 * k1))), ee


for g in (.2, .25, .3):
    lo, hi = .3, 5
    for _ in range(50):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if cpwg(m, g, 1.53, 4.5)[0] > 50 else (lo, m)
    zz = [cpwg(lo + dw, g + dg, h, er)[0] for dw, dg in ((-.05, .05), (.05, -.05)) for h in (1.4, 1.65) for er in (4.2, 4.7)]
    print(f"  spazio {g:.2f} mm: larghezza {lo:.2f} mm (h 1,53, er 4,5); con tolleranze {min(zz):.0f}-{max(zz):.0f} ohm; lunghezza d'onda sulla linea {299.8/868/sqrt(cpwg(lo, g, 1.53, 4.5)[1])*1e3:.0f} mm")
print("== Piste di potenza")
RQ = .000498                                         # ohm per quadro, rame 35 um a 25 C
def ipc(w_mm, dt):                                   # IPC-2221, strato esterno, 35 um
    return .048 * dt ** .44 * (w_mm / .0254 * 1.378) ** .725
print(f"  pista 2 mm: {RQ/2*1e3:.2f} mohm/mm, {ipc(2, 10):.1f} A per +10 K; shunt INA 100 mohm a 0,8 A: 80 mV su 163,8")
