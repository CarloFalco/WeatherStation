"""A - Base stazione: contenitore del PCB, passacavi sul fondo, tetto col pannello, attacco a palo.

Coordinate della scheda (hardware/meccanica.yaml): u = X del PCB, v = Y del PCB, w = Z del PCB.
Montata sul palo: v verso l'alto, w verso il fronte (lontano dal palo).
"""
import math

import yaml
from build123d import Plane, Polyline, RectangleRounded, Solid, Vector, extrude, import_step, make_face

from params import P, Q, ROOT  # noqa: E401
from util import Assieme, Pezzo, Voce, box, cyl, cyl_x, cyl_y, prisma_xz, Pos
from minuteria import PCB, OTTONE, acciaio, inserto
import braccio as BR

B, T, V, TOL = Q.base, Q.tetto, Q.viteria, Q.tolleranze
MEC = yaml.safe_load((ROOT / "hardware" / "meccanica.yaml").read_text(encoding="utf-8"))
STEP_PCB = ROOT / "hardware" / "fab" / "weatherstation.step"
ASA = Q.densita.asa

PCB_W, PCB_H = MEC["scheda"]["larghezza_x"], MEC["scheda"]["altezza_y"]
# morsetti a vite sul bordo alto (D-036), da meccanica.yaml
MORSETTI = MEC["morsetti"]
H_EFF = max(PCB_H, max(m["ingombro"][3] for m in MORSETTI))
U0, U1 = -B.margine_sx, PCB_W + B.margine_dx
V0, V1 = -B.margine_sotto, H_EFF + B.morsetti_curva
S = B.parete
UE0, UE1, VE0, VE1 = U0 - S, U1 + S, V0 - S, V1 + S           # esterno del corpo
W_FONDO = MEC["scheda"]["z"][0] - B.luce_sotto_pcb             # faccia interna della schiena
W_DIETRO = W_FONDO - B.schiena_s
W_BORDO, W_COP, W_FRONTE = B.w_bordo, B.w_coperchio, B.w_coperchio + B.coperchio_s
SK = B.gonna_gioco + B.gonna_s                                  # ingombro della gonna oltre il corpo
ASSE_PALO_U = PCB_W / 2
ASSE_PALO_W = W_DIETRO - BR.SELLA_X
CORPO_COL = (215, 215, 205)

JACK = MEC["prese_rj"]
# il cavo della presa INA3221 resta dentro il contenitore: dal fondo escono solo i sensori
JACK_INTERNO = next(j for j in JACK if j["funzione"] == "INA3221")
JACK_FUORI = [j for j in JACK if j is not JACK_INTERNO]
CAVI_U = [j["asse_x"] for j in JACK]
ORECCHIE_V = [V0 + B.orecchie_dal_bordo, (V0 + V1) / 2, V1 - B.orecchie_dal_bordo]
STAFFA_VITI_U = [-B.staffa_viti_fuori, PCB_W + B.staffa_viti_fuori]
STAFFA_PIASTRA_U = [-B.staffa_piastra_fuori, PCB_W + B.staffa_piastra_fuori]
APERTURA_U = [min(CAVI_U) - B.apertura_oltre[0], max(CAVI_U) + B.apertura_oltre[1]]
PIASTRA_U = [APERTURA_U[0] - B.piastra_oltre, APERTURA_U[1] + B.piastra_oltre]
PIASTRA_VITI_U = [APERTURA_U[0] - B.piastra_viti_oltre, APERTURA_U[1] + B.piastra_viti_oltre]
GOCCIA_U = [PIASTRA_U[0] - B.goccia_oltre, PIASTRA_U[1] + B.goccia_oltre]
PANNELLO_U = APERTURA_U[0] + B.cavo_pannello_oltre
SMA_UW = (APERTURA_U[0] - B.sma_fuori, B.sma_w)
SFIATO_UW = (PCB_W + B.sfiato_fuori, B.sfiato_w)
MODULO_U0 = U0 + B.modulo_dal_fianco
BATTERIA_U0 = PCB_W + B.batteria_fuori
ALTO_COPERCHIO = VE1 + SK
TETTO_V = ALTO_COPERCHIO + T.alto_sopra
MENSOLA_V = ALTO_COPERCHIO + T.mensola_sopra
PALO_V = (V0 - B.palo_oltre, TETTO_V + B.palo_oltre)


# ------------------------------------------------------------------ primitive
def cyl_u(r, u0, u1, v, w):
    return cyl_x(r, u0, u1, v, w)


def cyl_v(r, v0, v1, u, w):
    return cyl_y(r, v0, v1, u, w)


def cyl_w(r, w0, w1, u, v):
    return cyl(r, w0, w1, u, v)


def tondo(u0, u1, v0, v1, r, w0, w1):
    """Parallelepipedo con spigoli raggiati nel piano (u, v)."""
    faccia = Pos((u0 + u1) / 2, (v0 + v1) / 2, w0) * RectangleRounded(u1 - u0, v1 - v0, r)
    return extrude(faccia, amount=w1 - w0)


def anello_tondo(dentro, fuori, w0, w1):
    """Cornice fra due offset (verso l'esterno) del vano interno."""
    def r(o):
        return tondo(U0 - o, U1 + o, V0 - o, V1 + o, B.raggio_angoli + o, w0, w1)
    return r(fuori) - r(dentro)


def in_palo(solido, v0):
    """Dalle coordinate della sella (asse palo = z, verso il sensore = x) a quelle della scheda."""
    return Plane(origin=(ASSE_PALO_U, v0, ASSE_PALO_W), x_dir=(0, 0, 1), z_dir=(0, 1, 0)) * solido


def nel_tetto(solido):
    """Dalle coordinate del tetto (x = traverso, y = -pendenza, z = normale) a quelle della scheda."""
    a = math.radians(T.inclinazione)
    piano = Plane(origin=(ASSE_PALO_U, TETTO_V, T.w_alto), x_dir=(1, 0, 0), z_dir=(0, math.cos(a), math.sin(a)))
    return piano * solido


# ------------------------------------------------------------------ corpo
def _fori_pcb():
    return [(h["x"], h["y"]) for h in MEC["fori_fissaggio"]]


def _viti_staffa():
    return [(u, v0 + B.sella_vite_v) for v0 in B.staffe_v for u in STAFFA_VITI_U]


def _viti_piastra():
    return [(u, w, i) for u in PIASTRA_VITI_U for i, w in enumerate(B.piastra_viti_w)]


def _moduli():
    """[(nome, u0, u1, v0, v1, altezza)] dei moduli sulla schiena (lato lungo lungo v)."""
    car, ina = P["caricatore"]["ingombro_mm"], P["moduli_mm"]["ina3221"]
    return [("caricatore", MODULO_U0, MODULO_U0 + car[1], B.caricatore_v0, B.caricatore_v0 + car[0], car[2]),
            ("ina3221", MODULO_U0, MODULO_U0 + ina["p"], B.ina_v0, B.ina_v0 + ina["l"], ina["h"])]


def _w_modulo():
    return W_FONDO + B.modulo_rialzo


def _colonne_modulo(m):
    _, u0, u1, v0, v1, h = m
    uc = (u0 + u1) / 2
    return [(uc, v0 - B.fascetta_fuori), (uc, v1 + B.fascetta_fuori)]


def _batteria_w():
    """(faccia inferiore del portabatteria, asse della cella)."""
    w0 = W_FONDO + B.batteria_rialzo
    return w0, w0 + B.porta_fondo + B.cella_d / 2


def _viti_batteria():
    du, dv, _ = B.porta_dim
    vc = B.batteria_v0 + dv / 2
    return [(BATTERIA_U0 + du / 2, vc + s * B.porta_interasse / 2) for s in (-1, 1)]


def corpo():
    s = tondo(UE0, UE1, VE0, VE1, B.raggio_angoli + S, W_DIETRO, W_BORDO)
    s -= tondo(U0, U1, V0, V1, B.raggio_angoli, W_FONDO, W_BORDO + 1)
    # colonnine del PCB
    for u, v in _fori_pcb():
        s += cyl_w(B.colonna_d / 2, W_FONDO - 0.1, MEC["scheda"]["z"][0], u, v)
        s -= cyl_w(V.inserto_m3_foro / 2, MEC["scheda"]["z"][0] - B.colonna_inserto_p, 1, u, v)
    # rinforzi interni per gli inserti dell'attacco a palo (ciechi: la schiena non si fora)
    for u, v in _viti_staffa():
        s += cyl_w(B.colonna_d / 2, W_FONDO - 0.1, W_FONDO + B.rinforzo_h, u, v)
        s -= cyl_w(V.inserto_m3_foro / 2, W_DIETRO - 1, W_DIETRO + B.schiena_inserto_p, u, v)
    # borchie del portabatteria
    for u, v in _viti_batteria():
        s += cyl_w(B.colonna_d / 2, W_FONDO - 0.1, _batteria_w()[0], u, v)
        s -= cyl_w(V.m25_foro_pilota / 2, _batteria_w()[0] - B.porta_pilota_p, _batteria_w()[0] + 1, u, v)
    # sedi dei moduli (angoli) e colonne delle fascette
    g, p, a = TOL.accoppiamento * 2, B.modulo_parete, B.modulo_angolo
    for m in _moduli():
        _, u0, u1, v0, v1, h = m
        for su, ue in ((-1, u0 - g), (1, u1 + g)):
            for sv, ve in ((-1, v0 - g), (1, v1 + g)):
                ang = box(min(ue - su * a, ue + su * p), max(ue - su * a, ue + su * p),
                          min(ve - sv * a, ve + sv * p), max(ve - sv * a, ve + sv * p),
                          W_FONDO - 0.1, _w_modulo() + B.modulo_bordo)
                ang -= box(u0 - g, u1 + g, v0 - g, v1 + g, _w_modulo(), W_BORDO)
                s += ang
        for u, v in _colonne_modulo(m):
            cima = _w_modulo() + h
            s += cyl_w(B.colonna_d / 2, W_FONDO - 0.1, cima, u, v)
            s -= cyl_w(V.m25_foro_pilota / 2, cima - B.fascetta_pilota_p, cima + 1, u, v)
    # fondo: apertura passacavi, borchie degli inserti della piastra
    for u, w, _ in _viti_piastra():
        s += cyl_v(B.colonna_d / 2, V0 - 0.1, V0 + B.fondo_rinforzo, u, w)
        s -= cyl_v(V.inserto_m3_foro / 2, VE0 - 1, VE0 + V.inserto_m3_prof, u, w)
    s -= box(APERTURA_U[0], APERTURA_U[1], VE0 - 1, V0 + 1, B.apertura_w[0], B.apertura_w[1])
    # gocciolatoio attorno alla piastra
    gu0, gu1, gw1, gs, gh = GOCCIA_U[0], GOCCIA_U[1], B.goccia_w, B.goccia_s, B.goccia_h
    cornice = box(gu0, gu1, VE0 - gh, VE0 + 0.1, W_DIETRO, gw1)
    cornice -= box(gu0 + gs, gu1 - gs, VE0 - gh - 1, VE0 + 1, W_DIETRO + gs, gw1 - gs)
    s += cornice
    # antenna SMA e sfiato
    au, aw = SMA_UW
    s -= cyl_v(B.sma_foro / 2, VE0 - 1, V0 + 1, au, aw)
    su, sw = SFIATO_UW
    s += cyl_v(B.sfiato_d / 2, V0 - 0.1, V0 + B.sfiato_h, su, sw)
    s -= cyl_v(B.sfiato_foro / 2, VE0 - 1, V0 + B.sfiato_h + 1, su, sw)
    # gola del cordino
    m, gw = S / 2, B.gola_w / 2
    s -= anello_tondo(m - gw, m + gw, W_BORDO - B.gola_p, W_BORDO + 1)
    # orecchie laterali con inserto, smussate sotto per stampare senza supporti
    for seg, ue in ((-1, UE0), (1, UE1)):
        for v in ORECCHIE_V:
            l, hw = B.orecchia_l, B.orecchia_w / 2
            w1 = B.orecchia_top
            w0 = w1 - B.orecchia_s
            pts = [(ue - seg * 0.5, w1), (ue + seg * l, w1), (ue + seg * l, w0),
                   (ue - seg * 0.5, w0 - l - 0.5)]
            s += prisma_xz(pts, v - hw, v + hw)
            s -= cyl_w(V.inserto_m3_foro / 2, w1 - V.inserto_m3_prof, w1 + 1, ue + seg * B.vite_orecchia, v)
    return s


def guarnizione():
    """Cordino schiacciato nella gola."""
    m, gw = S / 2, B.gola_w / 2
    return anello_tondo(m - gw, m + gw, W_BORDO - B.gola_p, W_BORDO)


def coperchio():
    r = B.raggio_angoli + S
    s = tondo(UE0, UE1, VE0, VE1, r, W_BORDO, W_FRONTE)
    s -= tondo(U0, U1, V0, V1, B.raggio_angoli, W_BORDO - 1, W_COP)
    # gonna su tetto e fianchi (labirinto); il fondo resta libero perché l'acqua non ristagni
    fuori = tondo(UE0 - SK, UE1 + SK, VE0 - 30, VE1 + SK, r + SK, B.gonna_w0, W_FRONTE)     # fianchi diritti fino in fondo
    dentro = tondo(UE0 - B.gonna_gioco, UE1 + B.gonna_gioco, VE0 - 30, VE1 + B.gonna_gioco, r + B.gonna_gioco,
                   B.gonna_w0 - 1, W_COP)
    gonna = fuori - dentro - tondo(UE0, UE1, VE0, VE1, r, W_COP - 0.1, W_FRONTE + 1)
    gonna -= box(UE0 - 30, UE1 + 30, VE0 - 40, VE0 + B.gonna_fine_v, B.gonna_w0 - 1, W_FRONTE + 1)
    s += gonna
    # orecchie con foro, smussate verso il fronte (il coperchio si stampa a faccia in giù)
    for seg, ue in ((-1, UE0), (1, UE1)):
        for v in ORECCHIE_V:
            hw = B.orecchia_w / 2
            w0 = B.orecchia_top + B.orecchia_luce
            w1 = w0 + B.linguetta_s
            ui, uf = ue + seg * (SK - 0.5), ue + seg * B.orecchia_l
            sporto = B.orecchia_l - SK + 0.5
            pts = [(ui, w0), (uf, w0), (uf, w1), (ui, w1 + sporto)]
            s += prisma_xz(pts, v - hw, v + hw)
            s -= cyl_w(V.m3_foro_passante / 2, w0 - 1, w1 + sporto + 1, ue + seg * B.vite_orecchia, v)
            s -= cyl_w(V.m3_testa_d / 2 + 0.4, w1, w1 + sporto + 1, ue + seg * B.vite_orecchia, v)
    return s


def piastra(meta):
    """Metà del passacavi: meta=0 posteriore, 1 anteriore. Si chiude attorno ai cavi."""
    w0, w1 = B.piastra_w
    wm = B.cavo_w
    z0, z1 = (w0, wm) if meta == 0 else (wm, w1)
    v0, v1 = VE0 - B.piastra_s, VE0
    s = box(PIASTRA_U[0], PIASTRA_U[1], v0, v1, z0, z1)
    for u in (j["asse_x"] for j in JACK_FUORI):
        s -= cyl_v((B.cavo_d - B.cavo_schiaccia) / 2, v0 - 1, v1 + 1, u, wm)
    s -= cyl_v((B.cavo_pannello_d - B.cavo_schiaccia) / 2, v0 - 1, v1 + 1, PANNELLO_U, wm)
    for u, w, i in _viti_piastra():
        if i == meta:
            s -= cyl_v(V.m3_foro_passante / 2, v0 - 1, v1 + 1, u, w)
            s -= cyl_v(V.m3_testa_d / 2 + 0.4, v0 - 1, v0 + B.piastra_lamatura, u, w)
    return s


def fascetta(m):
    _, u0, u1, v0, v1, h = m
    z0 = _w_modulo() + h
    (uc, va), (_, vb) = _colonne_modulo(m)
    s = box(uc - B.fascetta_w / 2, uc + B.fascetta_w / 2, va - B.colonna_d / 2, vb + B.colonna_d / 2, z0, z0 + B.fascetta_s)
    for u, v in _colonne_modulo(m):
        s -= cyl_w(V.m25_foro_passante / 2, z0 - 1, z0 + B.fascetta_s + 1, u, v)
    return s


def staffa_base():
    """Mezza sella con piastra: si avvita alla schiena dal lato palo, poi si chiude col cavallotto."""
    s = in_palo(BR.sella(1), 0)
    w0 = W_DIETRO - B.staffa_s
    s += box(STAFFA_PIASTRA_U[0], STAFFA_PIASTRA_U[1], 0, Q.braccio.sella_h, w0, W_DIETRO) \
        - cyl_v(BR.R_PALO + TOL.accoppiamento, -1, Q.braccio.sella_h + 1, ASSE_PALO_U, ASSE_PALO_W)
    for u in STAFFA_VITI_U:
        s -= cyl_w(V.m3_foro_passante / 2, w0 - 1, W_DIETRO + 1, u, B.sella_vite_v)
        s -= cyl_w(V.m3_testa_d / 2 + 0.4, w0 - 1, w0 + B.staffa_lamatura, u, B.sella_vite_v)
    return s


# ------------------------------------------------------------------ tetto
def _pannello_yx():
    hx = P["pannello"]["larghezza_mm"] / 2
    y1 = -T.pannello_s0
    return hx, y1 - P["pannello"]["altezza_mm"], y1


def _viti_tetto():
    return [(sx * T.vite_x, -s) for sx in (-1, 1) for s in T.vite_s]


def tetto():
    """Lastra con guide a L: il pannello entra dall'alto e si ferma in basso."""
    hx, y0, y1 = _pannello_yx()
    sp = P["pannello"]["spessore_mm"]
    s = box(-T.larghezza / 2, T.larghezza / 2, -T.lunghezza, 0, 0, T.spessore)
    z0, z1, z2 = T.spessore - 0.1, T.spessore + sp + T.gioco, T.spessore + sp + T.gioco + T.labbro_s
    xi = hx + T.gioco
    for seg in (-1, 1):
        s += box(min(seg * xi, seg * (xi + T.guida_s)), max(seg * xi, seg * (xi + T.guida_s)),
                 y0 - T.gioco - T.guida_s, 0, z0, z2)
        s += box(min(seg * (xi - T.labbro), seg * xi), max(seg * (xi - T.labbro), seg * xi),
                 y0 - T.gioco - T.guida_s, -T.pannello_s0, z1, z2)
    s += box(-xi - T.guida_s, xi + T.guida_s, y0 - T.gioco - T.guida_s, y0 - T.gioco, z0, z2)
    s += box(-xi, xi, y0 - T.gioco, y0 - T.gioco + T.labbro, z1, z2)
    # passaggio del cavo del pannello (sotto il pannello)
    s -= box(-T.asola_x, T.asola_x, -T.asola_s[1], -T.asola_s[0], -1, T.spessore + 1)
    for x, y in _viti_tetto():
        s -= cyl(V.m3_foro_passante / 2, -1, T.spessore + 1, x, y)
        s -= cyl(V.m3_testa_d / 2 + 0.4, T.spessore - T.lamatura, T.spessore + 1, x, y)
    for x in T.fermo_x:
        s -= cyl(V.m3_foro_passante / 2, -1, T.spessore + 1, x, -T.fermo_s)
        s -= cyl(V.m3_testa_d / 2 + 0.4, -1, T.fermo_lamatura, x, -T.fermo_s)
    return s


def fermo_pannello():
    """Traversa di chiusura in alto, avvitata da SOTTO il tetto."""
    hx, _, _ = _pannello_yx()
    sp = P["pannello"]["spessore_mm"]
    z0, z1, z2 = T.spessore, T.spessore + sp + T.gioco, T.spessore + sp + T.gioco + T.labbro_s
    x = hx - T.fermo_gioco_x
    s = box(-x, x, -T.pannello_s0 + T.gioco, -T.fermo_top, z0, z2)
    xl = hx + T.gioco - T.labbro - T.fermo_gioco_x      # il labbro passa fra i labbri delle guide
    s += box(-xl, xl, -T.pannello_s0 - T.labbro, -T.pannello_s0 + T.gioco, z1, z2)
    for xf in T.fermo_x:
        s -= cyl(V.m3_foro_pilota / 2, z0 - 1, z0 + T.fermo_pilota_p, xf, -T.fermo_s)
    return s


def pannello():
    hx, y0, y1 = _pannello_yx()
    return box(-hx, hx, y0, y1, T.spessore, T.spessore + P["pannello"]["spessore_mm"])


def mensola_tetto():
    """Sella alta col piano inclinato che regge il tetto. Non tocca il contenitore."""
    s = in_palo(BR.sella(1), MENSOLA_V)
    wd = ASSE_PALO_W + BR.SELLA_X
    ux0, ux1 = ASSE_PALO_U - T.mensola_w / 2, ASSE_PALO_U + T.mensola_w / 2
    palo = cyl_v(BR.R_PALO + TOL.accoppiamento, MENSOLA_V - 1, TETTO_V, ASSE_PALO_U, ASSE_PALO_W)
    rampa = nel_tetto(box(-T.mensola_w / 2, T.mensola_w / 2, -T.rampa_s[1], -T.rampa_s[0], -T.rampa_n, 0))
    for x, y in _viti_tetto():
        rampa -= nel_tetto(cyl(V.inserto_m3_foro / 2, -V.inserto_m3_prof, 1, x, y))

    # profilo dei fianchi nel piano (w, v): sotto la faccia inferiore della rampa
    a = math.radians(T.inclinazione)
    n = T.rampa_n - 0.5

    def sotto(sl):
        return (T.w_alto + sl * math.cos(a) - n * math.sin(a), TETTO_V - sl * math.sin(a) - n * math.cos(a))

    w_alt, v_alt = sotto(T.rampa_s[0])
    w_bas, v_bas = sotto(T.rampa_s[1])
    wp = wd - T.mensola_s
    profilo = [(wp, MENSOLA_V), (w_bas, MENSOLA_V), (w_bas, v_bas), (w_alt, v_alt), (wp, v_alt)]
    for u0 in (ux0, ux1 - T.fianco_s):
        faccia = make_face(Polyline(*[(u0, v, w) for w, v in profilo], close=True))
        s += extrude(faccia, amount=T.fianco_s, dir=(1, 0, 0))
    schiena = box(ux0, ux1, MENSOLA_V, v_alt, wp, wd) - palo
    s += schiena + rampa
    return s


# ------------------------------------------------------------------ ingombri comprati
def _ingombro(q, z, nome, colore, gruppo="scheda"):
    u0, v0, u1, v1 = q
    return Voce(nome, box(u0, u1, v0, v1, z[0], z[1]), colore, 2.0, gruppo)


def taglio_reofori():
    return MEC["scheda"]["z"][0] - MEC["lato_saldature"]["sporgenza_reofori"]


def scheda_step():
    """Solidi dello STEP traslati, senza rifilatura (per i controlli di posizionamento)."""
    solidi = import_step(str(STEP_PCB)).solids()
    lastra = max(solidi, key=lambda s: s.bounding_box().size.X * s.bounding_box().size.Y)
    dz = -lastra.bounding_box().max.Z
    return [Pos(0, 0, dz) * s for s in solidi], Pos(0, 0, dz) * lastra


def _lora_uv():
    z = MEC["radio_lora"]["zona_senza_rame"]
    return z[0] + 0.5, z[1] + 1


def voci_morsetti():
    return [_ingombro(m["ingombro"], m["z"], f"morsetti_{i}", (60, 150, 90)) for i, m in enumerate(MORSETTI)]


def voci_scheda():
    """Scheda dallo STEP più gli ingombri che lo STEP non contiene."""
    # lo STEP ha lo zero sulla faccia inferiore: si porta la faccia superiore del laminato a w = 0
    solidi = import_step(str(STEP_PCB)).solids()
    lastra = max(solidi, key=lambda s: s.bounding_box().size.X * s.bounding_box().size.Y)
    dz = -lastra.bounding_box().max.Z
    # i modelli 3D hanno i reofori interi: si rifilano alla sporgenza dichiarata
    taglio = box(-10, PCB_W + 10, -10, PCB_H + 10, -60, taglio_reofori())
    v = []
    for i, s in enumerate(solidi):
        s = Pos(0, 0, dz) * s
        if s.bounding_box().min.Z < taglio_reofori() - 0.05:
            s = s - taglio
        v.append(Voce(f"pcb_{i}", s, PCB, 2.0, "scheda"))
    for j in JACK:
        v.append(_ingombro(j["ingombro"], j["z"], f"presa_{j['nome']}", (60, 60, 65)))
    d = MEC["devkit"]
    v.append(_ingombro(d["pcb"]["ingombro"], d["pcb"]["z"], "devkit_pcb", (40, 40, 120)))
    v.append(_ingombro(d["antenna"]["ingombro"], d["antenna"]["z"], "devkit_antenna", (60, 60, 140)))
    for k, u in enumerate(d["usb"]):
        q = [d["pcb"]["ingombro"][2] - B.usb_dentro, u["asse_y"] - u["larghezza_y"] / 2, u["faccia_x"],
             u["asse_y"] + u["larghezza_y"] / 2]
        v.append(_ingombro(q, [u["asse_z"] - u["altezza_z"] / 2, u["asse_z"] + u["altezza_z"] / 2], f"usb_{k}",
                           (170, 175, 180)))
    lu, lv = _lora_uv()
    lx, ly, lz = P["lora"]["ingombro_modulo_mm"]
    zt = MEC["radio_lora"]["modulo"]["z_max"]
    v.append(_ingombro([lu, lv, lu + lx, lv + ly], [zt - lz, zt], "modulo_lora", (40, 90, 160)))
    for c in MEC["componenti_alti"]:
        if c["nome"] == "F1":
            v.append(_ingombro(c["ingombro"], c["z"], "F1", (220, 180, 40)))
    j10 = MEC["connettore_batteria"]
    v.append(_ingombro(j10["ingombro"], [j10["z"][0], j10["z_con_cavo"]], "J10_con_spina", (230, 230, 210)))
    return v


def spina_rj(j):
    """Plug innestato dal basso nella presa (parte fuori dalla presa)."""
    u, w = j["asse_x"], B.cavo_w
    return box(u - B.plug_w / 2, u + B.plug_w / 2, -B.plug_fuori, -0.1, w - B.plug_h / 2, w + B.plug_h / 2)


def tubo(punti, d):
    """Cavo: cilindri fra i punti (u, v, w) con giunti sferici."""
    s = None
    for i, (a, b) in enumerate(zip(punti, punti[1:])):
        va, vb = Vector(*a), Vector(*b)
        seg = Solid.make_cylinder(d / 2, (vb - va).length, Plane(origin=va, z_dir=(vb - va).normalized()))
        s = seg if s is None else s + seg
        if i:
            s += Solid.make_sphere(d / 2, Plane(origin=va))
    return s


def percorsi_cavi():
    """{nome: (diametro, punti, elementi che il cavo tocca perché ci arriva)}.

    Tutti i cavi di potenza arrivano ai morsetti sul bordo alto della scheda (D-036);
    da fuori entrano solo il pannello e i cavi dei sensori.
    """
    fine = VE0 - B.cavo_coda
    out = {}
    for j in JACK_FUORI:
        u = j["asse_x"]
        out[f"cavo_{j['nome']}"] = (B.cavo_d - B.cavo_schiaccia, [(u, -B.plug_fuori, B.cavo_w), (u, fine, B.cavo_w)],
                                    [f"spina_{j['nome']}"])
    cu, basso, h = B.corsia_u, V0 + 6, H_EFF
    mod = {m[0]: m for m in _moduli()}
    v_car = (mod["caricatore"][3] + mod["caricatore"][4]) / 2
    v_ina = (mod["ina3221"][3] + mod["ina3221"][4]) / 2
    ub, wc = BATTERIA_U0 + B.porta_dim[0] / 2, _batteria_w()[1]
    w_in = B.morsetti_ingresso_w

    def al_morsetto(n, partenza, livello, w):
        """Coppia di fili che sale nella corsia, corre oltre il bordo alto ed entra nel morsetto n da +v."""
        m = MORSETTI[n]
        u, faccia = (m["x_vite_1"] + m["x_vite_2"]) / 2, m["ingombro"][3]
        v = h + B.corsa_alta + livello
        return partenza + [(cu, v, w), (u, v, w), (u, faccia + 4, w_in), (u, faccia, w_in)]

    # nome del morsetto (meccanica.yaml) -> (parte di partenza, punti fino alla corsia, livello, w)
    fili = {
        "J19": ("pannello", [(PANNELLO_U, fine, B.cavo_w), (PANNELLO_U, V0 + 5, B.cavo_w), (cu, V0 + 10, 19)], 0, 19),
        "J20": ("ina3221", [(mod["ina3221"][2], v_ina - 10, 2), (cu, v_ina - 10, 2)], 1.5, 2),
        "J21": ("caricatore", [(mod["caricatore"][2], v_car - 8, 2), (cu, v_car - 8, 6)], 3, 6),
        "J22": ("caricatore", [(mod["caricatore"][2], v_car + 8, 2), (cu, v_car + 8, 10)], 4.5, 10),
        "J23": ("ina3221", [(mod["ina3221"][2], v_ina, 6), (cu, v_ina, 14)], 6, 14),
        "J24": ("batteria", [(ub, B.batteria_v0 + 2, wc), (ub, basso, -3), (cu, basso, -3), (cu, basso + 6, 15)], 7.5, 17),
        "J25": ("ina3221", [(mod["ina3221"][2], v_ina + 10, 6), (cu, v_ina + 10, 21)], 9, 18),
    }
    for n, m in enumerate(MORSETTI):
        da, partenza, livello, w = fili[m["nome"]]
        arriva = [f"morsetti_{n}"]
        arriva += {"ina3221": ["modulo_ina3221"], "caricatore": ["modulo_caricatore"],
                   "batteria": ["portabatteria", "cella_18650"], "pannello": []}[da]
        out[f"cavo_{m['nome']}_{da}"] = (B.cavo_potenza_d - (B.cavo_schiaccia if da == "pannello" else 0),
                                         al_morsetto(n, partenza, livello, w), arriva)
    j = JACK_INTERNO
    u, w = j["asse_x"], B.cavo_interno_w
    out[f"cavo_{j['nome']}"] = (B.cavo_d, [(u, -B.plug_fuori, B.cavo_w), (u, -28, B.cavo_w), (u, -34, w), (cu, -34, w),
                                         (cu, v_ina - 16, w), (mod["ina3221"][2], v_ina - 16, 6)],
                                [f"spina_{j['nome']}", "modulo_ina3221"])
    lu, lv = _lora_uv()
    su, sw = SMA_UW
    out["cavo_antenna"] = (B.cavo_antenna_d, [(lu, lv + 14, 16), (-4, lv + 22, 20), (-20, lv + 18, 20), (su, lv, 21),
                                              (su, V0 + 12, 18), (su, V0 + 2.5, sw)], ["modulo_lora", "antenna_sma"])
    return out


def voci_interne():
    v = []
    for m in _moduli():
        nome, u0, u1, v0, v1, h = m
        v.append(Voce(f"modulo_{nome}", box(u0, u1, v0, v1, _w_modulo(), _w_modulo() + h), PCB, 2.0, "comprato"))
    du, dv, dw = B.porta_dim
    w0, wc = _batteria_w()
    ub, vb = BATTERIA_U0, B.batteria_v0
    porta = box(ub, ub + du, vb, vb + dv, w0, w0 + dw)
    porta -= cyl_v(B.cella_d / 2 + 0.3, vb + (dv - B.cella_l) / 2, vb + (dv + B.cella_l) / 2, ub + du / 2, wc)
    porta -= box(ub + du / 2 - B.cella_d / 2 - 0.3, ub + du / 2 + B.cella_d / 2 + 0.3,
                 vb + (dv - B.cella_l) / 2, vb + (dv + B.cella_l) / 2, wc, w0 + dw + 1)
    for u, vv in _viti_batteria():
        porta -= cyl_w(V.m25_foro_passante / 2, w0 - 1, wc, u, vv)
        porta -= cyl_w(V.m25_testa_d / 2 + 0.3, w0 + B.porta_fondo - V.m25_testa_h - 0.3, wc, u, vv)
    v.append(Voce("portabatteria", porta, (50, 50, 55), 1.2, "comprato"))
    v.append(Voce("cella_18650", cyl_v(B.cella_d / 2, vb + (dv - B.cella_l) / 2, vb + (dv + B.cella_l) / 2,
                                       ub + du / 2, wc), (60, 140, 200), 2.5, "comprato"))
    au, aw = SMA_UW
    ant = cyl_v(B.antenna_d / 2, VE0 - B.antenna_l, VE0 - 0.05, au, aw) + \
        cyl_v(B.sma_foro / 2 - 0.05, VE0 - 0.1, V0, au, aw) + cyl_v(B.sma_dado_d / 2, V0, V0 + B.sma_dado_h, au, aw)
    v.append(Voce("antenna_sma", ant, (25, 25, 25), 1.5, "comprato"))
    for j in JACK:
        v.append(Voce(f"spina_{j['nome']}", spina_rj(j), (200, 200, 180), 1.2, "comprato"))
    for nome, (d, pts, _) in percorsi_cavi().items():
        v.append(Voce(nome, tubo(pts, d), (30, 30, 30), 1.5, "cavo"))
    return v


def voci_viteria():
    v = []
    zt = 0.0
    for i, (u, vv) in enumerate(_fori_pcb()):
        zp = MEC["scheda"]["z"][0]
        v.append(inserto(f"inserto_pcb_{i}", V.inserto_m3_foro, V.inserto_m3_l, u, vv, zp - V.inserto_m3_l,
                         V.m3_foro_pilota))
        v.append(acciaio(f"vite_M3x6_pcb_{i}", cyl_w(V.m3_testa_d / 2, zt, zt + V.m3_testa_h, u, vv)
                         + cyl_w(V.m3_foro_pilota / 2, zt - B.vite_pcb_l, zt, u, vv)))
    for i, (u, vv) in enumerate(_viti_staffa()):
        wt = W_DIETRO - B.staffa_s + B.staffa_lamatura
        v.append(acciaio(f"vite_M3x8_palo_{i}", cyl_w(V.m3_testa_d / 2, wt - V.m3_testa_h, wt, u, vv)
                         + cyl_w(V.m3_foro_pilota / 2, wt, wt + V.m3_vite_l, u, vv)))
    for seg, ue in ((-1, UE0), (1, UE1)):
        for k, vv in enumerate(ORECCHIE_V):
            u = ue + seg * B.vite_orecchia
            wt = B.orecchia_top + B.orecchia_luce + B.linguetta_s
            v.append(acciaio(f"vite_M3x10_coperchio_{'sd'[seg > 0]}{k}",
                             cyl_w(V.m3_testa_d / 2, wt, wt + V.m3_testa_h, u, vv)
                             + cyl_w(V.m3_foro_pilota / 2, wt - B.vite_coperchio_l, wt, u, vv)))
    for i, (u, w, _) in enumerate(_viti_piastra()):
        vt = VE0 - B.piastra_s + B.piastra_lamatura
        v.append(acciaio(f"vite_M3x8_piastra_{i}", cyl_v(V.m3_testa_d / 2, vt - V.m3_testa_h, vt, u, w)
                         + cyl_v(V.m3_foro_pilota / 2, vt, vt + V.m3_vite_l, u, w)))
    w0 = _batteria_w()[0]
    for i, (u, vv) in enumerate(_viti_batteria()):
        zt = w0 + B.porta_fondo - V.m25_testa_h - 0.3
        v.append(acciaio(f"vite_M2.5_batteria_{i}", cyl_w(V.m25_testa_d / 2, zt, zt + V.m25_testa_h, u, vv)
                         + cyl_w(V.m25_foro_pilota / 2, zt - B.vite_batteria_l, zt, u, vv)))
    for m in _moduli():
        for i, (u, vv) in enumerate(_colonne_modulo(m)):
            zt = _w_modulo() + m[5] + B.fascetta_s
            v.append(acciaio(f"vite_M2.5_fascetta_{m[0]}_{i}", cyl_w(V.m25_testa_d / 2, zt, zt + V.m25_testa_h, u, vv)
                             + cyl_w(V.m25_foro_pilota / 2, zt - B.vite_fascetta_l, zt, u, vv)))
    return v


def voci_esterne():
    """Attacco a palo, tetto, mensola, pannello e palo."""
    v = []
    for i, v0 in enumerate(B.staffe_v):
        v.append(Voce(f"staffa_base_{i}", Pos(0, v0, 0) * staffa_base(), (90, 95, 100), ASA, stampato=True))
        v.append(Voce(f"cavallotto_{i}", in_palo(BR.cavallotto(), v0), (120, 125, 130), ASA, stampato=True))
    v.append(Voce("mensola_tetto", mensola_tetto(), (90, 95, 100), ASA, stampato=True))
    v.append(Voce("cavallotto_tetto", in_palo(BR.cavallotto(), MENSOLA_V), (120, 125, 130), ASA, stampato=True))
    v.append(Voce("tetto", nel_tetto(tetto()), (232, 232, 225), ASA, stampato=True))
    v.append(Voce("fermo_pannello", nel_tetto(fermo_pannello()), (240, 170, 60), ASA, stampato=True))
    v.append(Voce("pannello", nel_tetto(pannello()), (40, 50, 90), 2.5, "comprato"))
    for i, (x, y) in enumerate(_viti_tetto()):
        z = T.spessore - T.lamatura
        v.append(acciaio(f"vite_M3x8_tetto_{i}", nel_tetto(cyl(V.m3_testa_d / 2, z, z + V.m3_testa_bassa_h, x, y)
                                                          + cyl(V.m3_foro_pilota / 2, z - V.m3_vite_l, z, x, y))))
    for i, x in enumerate(T.fermo_x):
        z = T.fermo_lamatura
        v.append(acciaio(f"vite_M3x8_fermo_{i}", nel_tetto(cyl(V.m3_testa_d / 2, z - V.m3_testa_h, z, x, -T.fermo_s)
                                                          + cyl(V.m3_foro_pilota / 2, z, z + T.vite_fermo_l, x, -T.fermo_s))))
    v.append(Voce("palo", cyl_v(BR.R_PALO, PALO_V[0], PALO_V[1], ASSE_PALO_U, ASSE_PALO_W), (160, 160, 150), 2.7,
                  "comprato"))
    return v


def costruisci():
    c, cp = corpo(), coperchio()
    pa, pb = piastra(0), piastra(1)
    fc, fi = (fascetta(m) for m in _moduli())
    voci = [Voce("corpo", c, CORPO_COL, ASA, stampato=True),
            Voce("coperchio", cp, (228, 228, 220), ASA, stampato=True),
            Voce("guarnizione", guarnizione(), (30, 30, 30), 1.1, "comprato"),
            Voce("piastra_a", pa, (240, 170, 60), ASA, stampato=True),
            Voce("piastra_b", pb, (200, 140, 50), ASA, stampato=True),
            Voce("fascetta_caricatore", fc, (240, 170, 60), ASA, stampato=True),
            Voce("fascetta_ina3221", fi, (240, 170, 60), ASA, stampato=True)]
    voci += voci_scheda() + voci_morsetti() + voci_interne() + voci_viteria() + voci_esterne()
    pezzi = [Pezzo("base_corpo", c, 1),
             Pezzo("base_coperchio", cp, 1, "ASA", (180, 0, 0)),
             Pezzo("passacavi_posteriore", pa, 1, "ASA", (90, 0, 0)),
             Pezzo("passacavi_anteriore", pb, 1, "ASA", (90, 0, 0)),
             Pezzo("fascetta_caricatore", fc, 1, "PETG"),
             Pezzo("fascetta_ina3221", fi, 1, "PETG"),
             Pezzo("staffa_base", staffa_base(), 2, "ASA", (90, 0, 0)),
             Pezzo("mensola_tetto", mensola_tetto(), 1, "ASA", (90, 0, 0)),
             Pezzo("tetto", tetto(), 1),
             Pezzo("fermo_pannello", fermo_pannello(), 1),
             BR.pezzi()[1]]
    pezzi[-1].qta = 3            # 2 per la base, 1 per il tetto (registro.py somma quelli dei sensori)
    info = {"esterno_mm": [round(UE1 - UE0 + 2 * B.orecchia_l, 1), round(VE1 - VE0 + SK, 1), round(W_FRONTE - W_DIETRO, 1)],
            "cordino_mm": round(2 * (U1 - U0 + V1 - V0 + 2 * S)),
            "scheda_mm": [PCB_W, PCB_H], "morsetti": len(MORSETTI)}
    contatti = {frozenset((c, e)) for c, (_, _, ee) in percorsi_cavi().items() for e in ee}
    return pezzi, Assieme("base", voci, contatti=contatti), info
