"""Simulazione ngspice (libreria inclusa in KiCad): batteria invertita, avvio della carica, fili INA3221 mancanti, blocco gelo.

Modelli semplificati, NON del produttore: MOSFET livello 1 tarati su RDS(on), soglia e capacita' dei datasheet AO3400A/AO3401A;
BAT54 con la caduta massima del datasheet; DW01A ridotto alle uscite OD/OC; caricatore = 4,2 V con limite di 0,8 A;
LM2903B = comparatore ideale a collettore aperto. Controlla logica e ordine di grandezza dei transitori, non sostituisce il banco.
"""
import ctypes as C
import os
import re
import sys
from kicad_env import ROOT

dll = next((ROOT / "bin").glob("*ngspice*.dll"), None) or "libngspice.so.0"
if hasattr(os, "add_dll_directory"):
    os.add_dll_directory(str(ROOT / "bin"))
ng = C.CDLL(str(dll))
log = []
CHAR = C.CFUNCTYPE(C.c_int, C.c_char_p, C.c_int, C.c_void_p)
EXIT = C.CFUNCTYPE(C.c_int, C.c_int, C.c_bool, C.c_bool, C.c_int, C.c_void_p)
_a = CHAR(lambda s, i, u: log.append(s.decode(errors="replace")) or 0)
_b = CHAR(lambda s, i, u: 0)
_c = EXIT(lambda *a: 0)
ng.ngSpice_Init(_a, _b, _c, None, None, None, None)

MODELS = """
.model NM NMOS (LEVEL=1 VTO={vto} KP=22 RD=8m RS=8m CGSO=0 CGDO=0 IS=1e-14)
.model PNPM PNP (IS={isq} BF={bf} VAF=100 CJE=10p CJC=5p)
.model NPNM NPN (IS={isq} BF={bf} VAF=100 CJE=8p CJC=4p TF=0.4n)
.model SCH D (IS=1.4e-8 RS=8 N=1.05 CJO=10p BV=40 EG=0.69 XTI=2)
.model BD D (IS=1e-11 RS=20m N=1.1 CJO=100p)
.model SMOD SW (VT=0.5 VH=0.1 RON=0.03 ROFF=1e9)
.options method=gear reltol=0.002 abstol=1n vntol=10u itl4=200 gmin=1e-12
.temp {temp}
"""
DECK = """* protezione batteria
""" + MODELS + """
* caricatore: 4,2 V con limite di corrente, solo in erogazione; il sole sale secondo SUN
Vsun SUN 0 PWL(0 {s0} 0.2m {s0} {tsun} {s1} 1 {s1})
Bchg 0 CHG I = V(SUN) * 0.4 * (1 + tanh((4.2 - V(CHG))*30))
Cchg CHG 0 57u IC={pow0}
Rchg CHG 0 100k
* modulo INA3221: tre shunt uniti su POW; fili ai morsetti con resistenza o interrotti
Rw3 CHG A3 {w3}
Rs3 A3 X 0.1
Rw2 BATP A2 {w2}
Rs2 A2 X 0.1
Rw1 VBIN A1 {w1}
Rs1 A1 X 0.1
Rwp X POW {wp}
Cx X 0 1n
Cpw POW 0 1n
* scheda: F1, C1, LDO e carico
Rf1 VBIN VB 0.2
Cvb VB 0 11u IC={vb0}
Rload VB 0 {rload}
Rvb VBIN 0 1MEG
* cella con contatto che puo' rimbalzare: polarita' {pol}
Vcell CP CM {vcell}
Rcell CP CPX 0.10
Vsw SW 0 PWL({pwl})
S1 CPX BATP SW 0 SMOD
S2 CM BATN SW 0 SMOD
* cella -> Q7 -> Q8 -> Q1 -> GND
M7 M OD BATN BATN NM W=1 L=1
D7 BATN M BD
M8 M OC PNG PNG NM W=1 L=1
D8 PNG M BD
{jp8}Rjp8 BATN PNG 0.02
M1 PNG G 0 0 NM W=1 L=1
D1 0 PNG BD
C1 G 0 {ciss}
C1b G PNG 60p
* U4: uscite alte quando alimentato correttamente, altrimenti a VSS
R31 BATP V1 2.2k
D10 BATN V1 SCH
R36 V1 VCC 4.7k
D14 BATN VCC SCH
C24 VCC BATN 100n IC={vcc0}
Rdw VCC BATN 1.2MEG
Bod OD BATN V = V(VCC,BATN) * 0.5 * (1 + tanh((V(VCC,BATN) - 2.4)*20))
Boc OC BATN V = V(VCC,BATN) * 0.5 * (1 + tanh((V(VCC,BATN) - 1.0)*20))
* comando di Q1
Q6 G B BATP PNPM
R29 B BATN 2.2MEG
R30 G 0 2.2MEG
D9 G BATP SCH
Q9 G B9 0 NPNM
R34 {q9src} B9 {r34}
R35 B9 0 {r35}
Rleak BATN 0 100MEG
Cb BATN 0 100p
Cbp BATP 0 100p
Cm M 0 50p
Cpn PNG 0 50p
Cod OD BATN 50p
Coc OC BATN 50p
.ic V(CHG)={pow0} V(G)={g0} V(VB)={vb0}
.tran {step} {tstop} 0 {step} UIC
.end
"""
GELO = """* blocco della carica al gelo: tensioni contro temperatura della NTC
""" + MODELS.replace("{vto}", "1").replace("{isq}", "1e-14") + """
.model PM PMOS (LEVEL=1 VTO=-0.9 KP=9 RD=8m RS=8m IS=1e-14)
Vpv PV 0 {vpv}
M5 PV PG VPS VPS PM W=1 L=1
D5 PV VPS BD
M10 VPV PG VPS VPS PM W=1 L=1
D10 VPV VPS BD
C18 VPV 0 1u
Rchg VPV 0 {rchg}
R26 VPS PG 100k
Dz PG VPS DZ
.model DZ D (IS=1e-14 BV=10 IBV=1m RS=5)
R37 PG QC 22k
{jp9}Rjp9 QC 0 0.02
Q11 QC QB 0 NPNM
R46 OK QB 100k
R45 VPS OK 100k
R38 VPS NTC 33k
Bntc NTC 0 I = V(NTC) / V(RN)
C28 NTC 0 1n
Vrn RN 0 PWL({ntc})
R39 VPS RC 9.1k
R40 RC 0 8.2k
R41 OK RC 68k
R42 VPS RH 100k
R43 RH 0 7.5k
R44 OK NTC 2.2MEG
* uscite a collettore aperto: 50 ohm verso massa quando l'ingresso - supera l'ingresso +
B1 OK 0 I = V(OK) * 0.01 * (1 + tanh((V(NTC) - V(RC))*2000))
B2 OK 0 I = V(OK) * 0.01 * (1 + tanh((V(RH) - V(NTC))*2000))
Cok OK 0 100p
Cps VPS 0 100n
.tran {step} {tstop} 0 {step}
.end
"""


def vec(name):
    class NC(C.Structure):
        _fields_ = [("r", C.c_double), ("i", C.c_double)]

    class VI(C.Structure):
        _fields_ = [("n", C.c_char_p), ("t", C.c_int), ("f", C.c_short), ("real", C.POINTER(C.c_double)), ("comp", C.POINTER(NC)), ("len", C.c_int)]
    ng.ngGet_Vec_Info.restype = C.POINTER(VI)
    p = ng.ngGet_Vec_Info(name.encode())
    if not p:
        sys.exit(f"ngspice: vettore {name} assente\n" + "\n".join(log[-15:]))
    return [p.contents.real[i] for i in range(p.contents.len)]


def solve(deck, titolo, tstop):
    """Prova piu' impostazioni numeriche: cambiano solo la tolleranza e il metodo, non il circuito."""
    base = "method=gear reltol=0.002 abstol=1n vntol=10u itl4=200 gmin=1e-12"
    for opt in (base, "method=trap reltol=0.003 abstol=10n vntol=50u itl4=500 gmin=1e-11", "method=gear reltol=0.01 abstol=100n vntol=100u itl4=1000 gmin=1e-10 cshunt=1e-11"):
        lines = [l.encode() for l in deck.replace(base, opt).strip().splitlines() if l] + [None]
        log.clear()
        ng.ngSpice_Command(b"destroy all")
        ng.ngSpice_Circ((C.c_char_p * len(lines))(*lines))
        ng.ngSpice_Command(b"run")
        t = vec("time")
        if t and t[-1] > 0.98 * tstop:
            return t
    sys.exit("ngspice non converge: " + titolo + "\n" + "\n".join(log[-8:]))


STAT = [0, 0]
MARG = [0.0]                     # frazione massima dell'energia ammessa
MAX = [0.0, 0.0, 0.0]            # batteria invertita: picco in A, durata in us, energia in mJ


def run(titolo, vcell, sole=1, pow0=None, g0=0.0, gia=True, rimbalzo=False, tstop=4e-3, step=0.5e-6, vto=1.05, ciss=690e-12, rload=100, bf=100, isq=1e-14, temp=25,
        jp8=False, manca=(), alba=False, mostra=False, q9src="PNG", r34="47k", r35="10k"):
    """gia: cella collegata dall'inizio, altrimenti inserita a 0,5 ms (con rimbalzi se richiesto)."""
    pow0 = (4.2 if sole and not alba else 0) if pow0 is None else pow0
    if gia:
        pwl = "0 1 1 1"
    elif rimbalzo:
        pwl, tt = "0 0", 0.5e-3
        for on, off in ((8e-6, 30e-6), (40e-6, 15e-6), (3e-6, 200e-6), (300e-6, 60e-6)):
            pwl += f" {tt} 0 {tt+1e-7} 1 {tt+on} 1 {tt+on+1e-7} 0"
            tt += on + off
        pwl += f" {tt} 0 {tt+1e-7} 1 1 1"
    else:
        pwl = "0 0 0.5m 0 0.5001m 1 1 1"
    R = lambda k: "1e9" if k in manca else "0.02"
    deck = DECK.format(vcell=vcell, pol="diritta" if vcell > 0 else "INVERTITA", s0=0 if alba or not sole else 1, s1=1 if sole else 0, tsun="1.5m", pow0=pow0, vb0=max(pow0 - .1, 0),
                       g0=g0, vcc0=0, pwl=pwl, tstop=tstop, step=step, vto=vto, ciss=ciss, rload=rload, bf=bf, isq=isq, temp=temp, jp8="" if jp8 else "*",
                       w1=R("CH1"), w2=R("CH2"), w3=R("CH3"), wp=R("POW"), q9src=q9src, r34=r34, r35=r35)
    t = solve(deck, titolo, tstop)
    g, bp, bn, vb, ch, vcc = (vec(n) for n in ("g", "batp", "batn", "vb", "chg", "vcc"))
    i = [-x for x in vec("vcell#branch")]
    k0 = next(k for k in range(len(t)) if t[k] > 2e-6)            # si saltano le condizioni iniziali forzate
    pk = max(i[k0:], key=abs)
    dur, last = 0.0, t[0]
    for k in range(1, len(t)):
        if abs(i[k]) > 2:
            dur += t[k] - t[k - 1]
    pn = vec("png")
    en = sum(abs(pn[k] * i[k]) * (t[k] - t[k - 1]) for k in range(max(k0, 1), len(t)) if abs(i[k]) > 2)      # energia in Q1 durante l'impulso
    imp, a, e = [], None, 0.0                       # singoli impulsi sopra 2 A: (durata, energia in mJ)
    for k in range(max(k0, 1), len(t)):
        if abs(i[k]) > 2:
            a = t[k - 1] if a is None else a
            e += abs(pn[k] * i[k]) * (t[k] - t[k - 1]) * 1e3
        elif a is not None:
            imp.append((t[k] - a, e)); a, e = None, 0.0
    if imp:
        MARG[0] = max(MARG[0], max(e / e_max(q) for q, e in imp), en * 1e3 / e_max(max(dur, 1e-9))) if vcell < 0 else MARG[0]
    d = dict(imp=imp, en=en * 1e3, g=g[-1], i=i[-1], pk=pk, dur=dur * 1e6, vbmin=min(vb[k0:]), chmin=min(ch[k0:]), ch=ch[-1], u4=vcc[-1] - bn[-1], u4min=min(a - b for a, b in zip(vcc, bn)), vb=vb[-1])
    STAT[0] += 1
    if mostra:
        print(f"  {titolo:58s} gate Q1 {d['g']:5.2f} V, cella {d['i']*1e3:8.1f} mA (picco {pk:6.1f} A, >2 A per {d['dur']:4.1f} us, {d['en']:.2f} mJ in Q1), CHG {d['ch']:.2f} V, LDO min {d['vbmin']:5.2f} V, U4 {d['u4']:5.2f} V")
    return d


def carica_ok(d, vcell, manca=()):
    if {"CH2", "CH3"} & set(manca):
        return abs(d["i"]) < 0.1
    return d["g"] > min(vcell, 4.0) - 0.4 and (d["i"] < -0.25 if vcell <= 3.8 else abs(d["i"]) < 0.8)


# AO3400A, fig. 10: potenza ammessa per un impulso singolo a 25 C (punti letti dal grafico), durata in s -> W
FIG10 = ((1.2e-5, 450), (2e-5, 330), (5e-5, 145), (1e-4, 100), (2e-4, 70), (1e-3, 28), (1e-2, 13))


def e_max(t, tamb=60):
    """Energia ammessa in mJ per un impulso di durata t, con ambiente a tamb (giunzione max 150 C). Sotto 12 us la curva manca: energia proporzionale a radice di t."""
    from math import exp, log, sqrt
    k = (150 - tamb) / 125
    if t <= FIG10[0][0]:
        return FIG10[0][1] * FIG10[0][0] * sqrt(t / FIG10[0][0]) * k * 1e3
    for (a, pa), (b, pb) in zip(FIG10, FIG10[1:]):
        if t <= b:
            return exp(log(pa) + log(pb / pa) * log(t / a) / log(b / a)) * t * k * 1e3
    return 0


def blocco_ok(d):
    MAX[:] = max(MAX[0], abs(d["pk"])), max(MAX[1], d["dur"]), max(MAX[2], d["en"])
    return d["g"] < 0.4 and abs(d["i"]) < 4e-3 and d["u4"] > -0.3 and d["u4min"] > -0.3 and d["vbmin"] > -0.3 and d["chmin"] > -0.3 and abs(d["pk"]) < 30 and all(e < e_max(t) for t, e in d["imp"]) and d["en"] <= e_max(d["dur"] * 1e-6)     # AO3400A: IDM 30 A; ogni impulso, e la somma, sotto la fig. 10


if __name__ == "__main__":
    import itertools
    E = []

    def chk(c, m):
        if not c:
            STAT[1] += 1
            E.append(m)
    GUAD = ((40, 3e-15), (300, 5e-14))
    CELLE = (2.3, 2.5, 2.8, 3.0, 3.3, 3.5, 3.7, 4.2)
    print("== Batteria diritta: la carica parte sempre (G1)")
    for v, (bf, isq), jp8, (nome, kw) in itertools.product(CELLE, GUAD, (False, True), (("Q1 spento, sole gia' presente", {}), ("POW da 0, alba", dict(alba=True)), ("inserita al sole con rimbalzo", dict(gia=False, rimbalzo=True)))):
        d = run(f"{v} V, {nome}, guadagno {bf}, JP8 {'chiuso' if jp8 else 'aperto'}", v, bf=bf, isq=isq, jp8=jp8, mostra=(bf == 40 and not jp8 and v in (2.3, 3.0, 4.2)), **kw)
        chk(carica_ok(d, v), f"diritta {v} V, {nome}, bf {bf}, jp8 {jp8}: gate {d['g']:.2f}, cella {d['i']:.3f} A")
    for temp in (-20, 60):
        d = run(f"2.5 V, Q1 spento, sole, {temp} C", 2.5, temp=temp, mostra=True)
        chk(carica_ok(d, 2.5), f"diritta 2,5 V a {temp} C")
    d = run("3.7 V, senza sole", 3.7, sole=0, mostra=True)
    chk(d["g"] > 3 and d["vb"] > 3.3, "diritta senza sole: scheda non alimentata")
    print("== Batteria invertita")
    for v, (bf, isq), jp8, (vto, ciss), rim in itertools.product((-2.3, -3.0, -3.7, -4.2), GUAD, (False, True), ((0.65, 890e-12), (1.45, 690e-12)), (False, True)):
        d = run(f"{v} V a caldo, Q1 acceso, soglia {vto}, guadagno {bf}, JP8 {'chiuso' if jp8 else 'aperto'}{', rimbalzo' if rim else ''}", v, g0=4.2, gia=False, rimbalzo=rim, vto=vto, ciss=ciss, bf=bf, isq=isq,
                jp8=jp8, step=0.1e-6, tstop=2.5e-3, mostra=(v == -4.2 and bf == 40))
        chk(blocco_ok(d), f"invertita {v} V, soglia {vto}, bf {bf}, jp8 {jp8}, rimbalzo {rim}: gate {d['g']:.2f}, cella {d['i']:.4f} A, U4 {d['u4']:.2f}/{d['u4min']:.2f}, LDO min {d['vbmin']:.2f}, picco {d['pk']:.0f} A, {d['dur']:.0f} us, {d['en']:.1f} mJ")
    for temp, sole in itertools.product((-20, 60), (0, 1)):
        d = run(f"-4.2 V, {'sole' if sole else 'buio'}, {temp} C", -4.2, sole=sole, temp=temp, mostra=True)
        chk(blocco_ok(d), f"invertita a {temp} C, sole {sole}: U4 {d['u4']:.3f} V")
    print("== Un filo del modulo INA3221 mancante (G2)")
    for w in ("POW", "CH1", "CH2", "CH3"):
        d = run(f"3.3 V diritta al sole, manca {w}", 3.3, manca=(w,), mostra=True)
        chk(carica_ok(d, 3.3, (w,)), f"manca {w}: cella {d['i']:.3f} A")
        d = run(f"-4.2 V INVERTITA a caldo, manca {w}", -4.2, g0=4.2, gia=False, manca=(w,), step=0.1e-6, tstop=2.5e-3, mostra=True)
        chk(blocco_ok(d), f"invertita, manca {w}")
    print(f"  massimi su tutti i casi invertiti: picco {MAX[0]:.0f} A, sopra 2 A per {MAX[1]:.0f} us in tutto, {MAX[2]:.1f} mJ in Q1; al piu' il {MARG[0]:.0%} dell'energia ammessa a 60 C")
    print("== Blocco gelo")
    from calcoli_ntc import rntc

    def gelo(titolo, punti, vpv, jp9=False, tstop=20e-3):
        ntc = " ".join(f"{t} {r}" for t, r in punti)
        t = solve(GELO.format(vpv=vpv, rchg=vpv / .7, jp9="" if jp9 else "*", ntc=ntc, tstop=tstop, step=5e-6, bf=100, temp=25), titolo, tstop)
        STAT[0] += 1
        return t, vec("vpv"), vec("vps"), vec("pg")
    for vpv in (5.0, 5.5, 8.6, 28.0):
        n = 200
        pts = [(k * 20e-3 / n, rntc(20 - 40 * k / n)) for k in range(n + 1)] + [(20e-3 + k * 20e-3 / n, rntc(-20 + 40 * k / n)) for k in range(1, n + 1)]
        t, v, ps, pg = gelo(f"rampa a {vpv} V", pts, vpv, tstop=40e-3)
        off = next((20 - 40 * a / 20e-3 for a, b in zip(t, v) if b < vpv / 2 and a > 1e-3), None)
        on = next((-20 + 40 * (a - 20e-3) / 20e-3 for a, b in zip(t, v) if b > vpv / 2 and a > 22e-3), None)
        vgs = max(a - b for a, b in zip(ps, pg))
        print(f"  pannello {vpv:4.1f} V: blocca a {off:.1f} C, riprende a {on:.1f} C, VGS massima {vgs:.1f} V, ingresso del caricatore {min(v[len(v)//3:]):.2f} V da bloccato")
        chk(0 < off < 3.5 and 3 < on < 6.5 and vgs < 11 and min(v) < 0.1, f"gelo a {vpv} V")
    for nome, r, jp9, atteso in (("NTC staccata", 1e9, False, 0), ("NTC in corto", 1, False, 0), ("25 C", rntc(25), False, 1), ("65 C", rntc(65), False, 0), ("NTC staccata, JP9 chiuso", 1e9, True, 1)):
        t, v, ps, pg = gelo(nome, [(0, r), (1, r)], 5.5, jp9)
        print(f"  {nome:28s} ingresso del caricatore {v[-1]:.2f} V: {'carica permessa' if v[-1] > 4 else 'carica bloccata'}")
        chk((v[-1] > 4) == bool(atteso), nome)
    print(f"simulazioni {STAT[0]}, errori {len(E)}")
    for e in E[:20]:
        print("ERRORE:", e)
    sys.exit(bool(E))
