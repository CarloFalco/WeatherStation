"""Simulazione ngspice (libreria inclusa in KiCad) della protezione da batteria invertita: Q1, Q6-Q9, D9, D10.

Modelli semplificati, NON del produttore: MOSFET livello 1 tarati su RDS(on), soglia e capacita' dei datasheet AO3400A;
DW01A ridotto alle uscite OD/OC legate alla sua alimentazione. Il caricatore e' una sorgente da 4,2 V limitata a 0,8 A.
Serve a controllare la logica e l'ordine di grandezza dei transitori, non a sostituire la prova al banco.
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

DECK = """* protezione batteria
.model NM NMOS (LEVEL=1 VTO={vto} KP=22 RD=8m RS=8m CGSO=0 CGDO=0 IS=1e-14)
.model PN PNP (IS=1e-14 BF=100 VAF=100 CJE=10p CJC=5p)
.model SCH D (IS=2e-7 RS=1 N=1.05 CJO=10p BV=40)
.model BD D (IS=1e-11 RS=20m N=1.1 CJO=100p)
* caricatore: 4,2 V con limite di corrente, solo in erogazione
Bchg 0 POW I = {chg} * 0.4 * (1 + tanh((4.2 - V(POW))*30))
Cpow POW 0 57u IC={pow0}
Rload POW 0 {rload}
* cella con interruttore di inserzione: polarita' {pol}
Vcell CP CM {vcell}
Rcell CP CPX 0.10
Vsw SW 0 PULSE(0 1 {tins} 10n 10n 1 2)
S1 CPX BATP SW 0 SMOD
S2 CM BATN SW 0 SMOD
.model SMOD SW (VT=0.5 VH=0.1 RON=0.03 ROFF=1e9)
Rsh BATP POW 0.13
* cella -> Q7 -> Q8 -> Q1 -> GND
M7 M OD BATN BATN NM W=1 L=1
D7 BATN M BD
M8 M OC PNG PNG NM W=1 L=1
D8 PNG M BD
M1 PNG G 0 0 NM W=1 L=1
D1 0 PNG BD
C1 G 0 {ciss}
C1b G PNG 60p
* DW01A: uscite alte quando alimentato correttamente, altrimenti a VSS
R31 BATP VCC 1k
C24 VCC BATN 100n IC=0
D10 BATN VCC SCH
Rdw VCC BATN 1.2MEG
Bod OD BATN V = V(VCC,BATN) * 0.5 * (1 + tanh((V(VCC,BATN) - 2.4)*20))
Boc OC BATN V = V(VCC,BATN) * 0.5 * (1 + tanh((V(VCC,BATN) - 1.0)*20))
* comando di Q1
Q6 G B POW PN
R29 B BATN 2.2MEG
R30 G 0 2.2MEG
{d9}D9 G POW SCH
{q9}Q9 G B9 0 NN
{q9}R34 B9 PNG 10k
.model NN NPN (IS=1e-14 BF=100 VAF=100 CJE=8p CJC=4p TF=0.4n)
Rleak BATN 0 100MEG
{jp8}Rjp8 BATN PNG 0.02
.options method=gear reltol=0.002 abstol=1n vntol=10u itl4=200 gmin=1e-12
Cb BATN 0 100p
Cbp BATP 0 100p
Cm M 0 50p
Cpn PNG 0 50p
Cod OD BATN 50p
Coc OC BATN 50p
.ic V(POW)={pow0} V(G)={g0}
.tran {step} {tstop} 0 {step} UIC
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


def run(titolo, vcell, chg, pow0, g0, tins=10e-6, tstop=2e-3, step=0.2e-6, vto=1.05, ciss=630e-12, rload=100, d9="", q9="", jp8="*"):
    deck = DECK.format(vcell=vcell, chg=chg, pow0=pow0, g0=g0, tins=tins, tstop=tstop, step=step, vto=vto, ciss=ciss, rload=rload, d9=d9, q9=q9, jp8=jp8, pol="diritta" if vcell > 0 else "INVERTITA")
    lines = [l.encode() for l in deck.strip().splitlines()] + [None]
    log.clear()
    ng.ngSpice_Command(b"destroy all")
    ng.ngSpice_Circ((C.c_char_p * len(lines))(*lines))
    ng.ngSpice_Command(b"run")
    t, p, g, bn = vec("time"), vec("pow"), vec("g"), vec("batn")
    i = [-x for x in vec("vcell#branch")]
    if not t:
        sys.exit("ngspice non converge: " + titolo + "\n" + "\n".join(log[-8:]))
    ok = t[-1] > 0.98 * tstop
    pk = max(i, key=abs)
    over = [k for k in range(len(t)) if abs(i[k]) > 2]
    dur = (t[over[-1]] - t[over[0]]) * 1e6 if over else 0
    print(f"  {titolo:62s} POW fine {p[-1]:5.2f} V (min {min(p):5.2f}), gate Q1 {g[-1]:5.2f} V, I cella fine {i[-1]*1e3:8.2f} mA, picco {pk:6.1f} A, >2 A per {dur:5.1f} us{'' if ok else '  INTERROTTA'}")
    return dict(ok=ok, pow=p[-1], pmin=min(p), g=g[-1], i=i[-1], pk=pk, dur=dur, bn=bn[-1])


if __name__ == "__main__":
    print("== Protezione da batteria invertita (modelli semplificati)")
    E = []
    chk = lambda c, m: E.append(m) if not c else None
    a = run("diritta, senza pannello", 3.7, 0, 0, 0)
    chk(a["g"] > 3 and a["pow"] > 3.4, "batteria diritta: Q1 non acceso")
    a = run("diritta, pannello acceso (Q1 parte spento)", 3.7, 1, 4.2, 0)
    chk(a["g"] > 3 and a["i"] < -0.3, "batteria diritta: non carica")
    a = run("INVERTITA, senza pannello", -4.2, 0, 0, 0)
    chk(a["g"] < 0.3 and abs(a["i"]) < 6e-3, "invertita senza pannello: corrente")
    a = run("INVERTITA, pannello acceso (Q1 parte spento)", -4.2, 1, 4.2, 0)
    chk(a["g"] < 0.3 and abs(a["i"]) < 6e-3 and a["pow"] > 4, "invertita con pannello: corrente")
    for v, c in ((0.65, 830e-12), (1.05, 630e-12), (1.45, 630e-12)):
        a = run(f"INVERTITA, pannello acceso, Q1 rimasto acceso (soglia {v} V)", -4.2, 1, 4.2, 4.2, vto=v, ciss=c, step=0.05e-6, tstop=1e-3)
        chk(a["g"] < 0.3 and abs(a["i"]) < 6e-3 and a["pmin"] > -0.3 and a["dur"] < 20, f"inserzione invertita a caldo, soglia {v}")
    a = run("INVERTITA, pannello acceso, Q1 rimasto acceso, JP8 chiuso", -4.2, 1, 4.2, 4.2, step=0.05e-6, tstop=1e-3, jp8="")
    chk(a["g"] < 0.3 and abs(a["i"]) < 6e-3 and a["pmin"] > -0.3 and a["dur"] < 20, "inserzione invertita con JP8 chiuso")
    print(f"errori {len(E)}")
    for e in E:
        print("ERRORE:", e)
    sys.exit(bool(E))
