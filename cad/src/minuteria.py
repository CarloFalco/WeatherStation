"""Ingombri dei componenti comprati (solo per assiemi e controlli, non si stampano)."""
from build123d import Plane, Solid

from params import Q
from util import Voce, cyl, cyl_x, cyl_y, hexprism, ring

ACCIAIO = (150, 155, 165)
OTTONE = (190, 160, 90)
MAGNETE = (200, 60, 60)
PCB = (30, 120, 70)
NERO = (40, 40, 45)


def acciaio(nome, solido, gruppo="fisso", colore=ACCIAIO):
    return Voce(nome, solido, colore, Q.densita.acciaio, gruppo)


def cuscinetto(nome, z0):
    """608 come due anelli: interno rotante, esterno fisso."""
    c = Q.cuscinetto
    ri, re, z1 = c.d_int / 2, c.d_est / 2, z0 + c.b
    return [acciaio(nome + "_int", ring(ri, c.anello_int_d / 2, z0, z1), "rotante"),
            acciaio(nome + "_est", ring(re - c.anello_est_s, re, z0, z1))]


def dado_m8(nome, z0, gruppo="rotante"):
    s = hexprism(Q.viteria.m8_dado_ch, z0, z0 + Q.viteria.m8_dado_h) - cyl(Q.cuscinetto.d_int / 2, z0 - 1, z0 + 20)
    return acciaio(nome, s, gruppo)


def dado_cieco_m8(nome, z0, z_barra, gruppo="rotante"):
    af, h = Q.viteria.m8_dado_ch, Q.viteria.m8_cieco_h
    e = Q.viteria.m8_cieco_esagono_h
    s = hexprism(af, z0, z0 + e) + cyl(af / 2, z0 + e, z0 + h)
    s -= cyl(Q.cuscinetto.d_int / 2, z0 - 1, z_barra)
    return acciaio(nome, s, gruppo)


def rondella(nome, ri, re, z0, h, x=0, y=0, gruppo="rotante"):
    return acciaio(nome, ring(ri, re, z0, z0 + h, x, y), gruppo)


def punta(d, estremo, verso):
    """Cilindro di lunghezza pari al margine richiesto, oltre l'estremo della vite."""
    m = Q.viteria.vite_margine_punta
    piano = Plane(origin=estremo, z_dir=verso)
    return Solid.make_cylinder(d * 0.49, m, piano)


def vite_z(nome, d_gambo, d_testa, h_testa, x, y, z_sotto_testa, lung, su=True, gruppo="fisso"):
    """Vite verticale. su=True: punta verso +Z (testa sotto); altrimenti testa sopra."""
    if su:
        s = cyl(d_testa / 2, z_sotto_testa - h_testa, z_sotto_testa, x, y) + \
            cyl(d_gambo / 2, z_sotto_testa, z_sotto_testa + lung, x, y)
    else:
        s = cyl(d_testa / 2, z_sotto_testa, z_sotto_testa + h_testa, x, y) + \
            cyl(d_gambo / 2, z_sotto_testa - lung, z_sotto_testa, x, y)
    v = acciaio(nome, s, gruppo)
    z = z_sotto_testa + lung if su else z_sotto_testa - lung
    v.punta = punta(d_gambo, (x, y, z), (0, 0, 1 if su else -1))
    return v


def inserto(nome, d_foro, prof, x, y, z0, d_int):
    return Voce(nome, ring(d_int / 2, d_foro / 2 - 0.01, z0, z0 + prof, x, y), OTTONE, 8.5)
