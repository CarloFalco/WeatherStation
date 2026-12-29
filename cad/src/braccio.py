"""Braccio per C e D (collare che stringe il corpo sensore) e attacco al palo."""
from params import PALO_D, Q
from util import Pezzo, Voce, box, cyl, cyl_x, cyl_y, hexprism, ring, Pos, Rot
from minuteria import acciaio, punta

B, V, T = Q.braccio, Q.viteria, Q.tolleranze
R_PALO = PALO_D / 2
SELLA_X = R_PALO + B.sella_margine
SELLA_Y = R_PALO + B.orecchia_w
VITE_Y = R_PALO + B.orecchia_w / 2
VITI_Z = (B.vite_palo_z, B.sella_h - B.vite_palo_z)
RI = Q.corpo.d_est / 2 + T.accoppiamento
RO = RI + B.collare_s
Z_COLLARE = B.collare_z  # quota (nel corpo sensore) della faccia inferiore del collare


def sella(lato):
    """Mezza sella: lato=+1 verso il sensore, -1 cavallotto."""
    g = B.luce_serraggio / 2
    s = box(min(lato * g, lato * SELLA_X), max(lato * g, lato * SELLA_X), -SELLA_Y, SELLA_Y, 0, B.sella_h)
    s -= cyl(R_PALO + T.accoppiamento, -1, B.sella_h + 1)
    for y in (-VITE_Y, VITE_Y):
        for z in VITI_Z:
            s -= cyl_x(V.m5_foro_passante / 2, -SELLA_X - 1, SELLA_X + 1, y, z)
    return s


def cavallotto():
    return sella(-1)


def braccio():
    """Sella + trave con canale cavo + collare spaccato. Asse palo in x=0, sensore in x=lunghezza."""
    L = B.lunghezza
    s = sella(1)
    s += box(R_PALO + 4, L - RI - 1, -B.trave_w / 2, B.trave_w / 2, 0, B.trave_h) - cyl(R_PALO + T.accoppiamento, -1, B.trave_h + 1)
    s += ring(RI, RO, 0, B.trave_h, L, 0)
    s -= box(SELLA_X, L - RO + 1, -B.canale_w / 2, B.canale_w / 2, -1, B.canale_h)
    zm = B.trave_h / 2
    g, sp, xv = B.taglio_collare / 2, B.orecchia_collare_s, L + RO + B.vite_collare_x
    for segno in (-1, 1):
        s += box(L + RI + 1, L + RO + B.orecchia_collare_l, min(segno * g, segno * (g + sp)),
                 max(segno * g, segno * (g + sp)), 0, B.trave_h) - cyl(RI, -1, B.trave_h + 1, L, 0)
    s -= box(L + RI - 2, L + RO + B.orecchia_collare_l + 1, -g, g, -1, B.trave_h + 1)
    s -= cyl_y(V.m4_foro_passante / 2, -(g + sp) - 2.5, g + sp + 2.5, x=xv, z=zm)
    meta = B.dado_collare_prof + 0.1
    dado = Rot(90, 0, 0) * hexprism(V.m4_dado_ch + B.dado_collare_gioco, -meta, meta)
    s -= Pos(xv, g + sp - B.dado_collare_prof, zm) * dado
    return s


def voci_braccio():
    """Braccio e cavallotto in coordinate del corpo sensore (asse sensore nell'origine)."""
    sposta = Pos(-B.lunghezza, 0, Z_COLLARE)
    v = [Voce("braccio", sposta * braccio(), (90, 95, 100), Q.densita.asa, stampato=True),
         Voce("cavallotto", sposta * cavallotto(), (120, 125, 130), Q.densita.asa, stampato=True)]
    i = 0
    for y in (-VITE_Y, VITE_Y):
        for z in VITI_Z:
            d = V.m5_foro_passante - 0.5                     # gambo M5
            fine = SELLA_X + V.m5_vite_l
            s = cyl_x(d / 2, -SELLA_X, fine, y, z) \
                + cyl_x(V.m5_testa_d / 2, -SELLA_X - V.m5_testa_h, -SELLA_X, y, z) \
                + (cyl_x(V.m5_dado_d / 2, SELLA_X, SELLA_X + V.m5_dado_h, y, z) - cyl_x(d / 2, SELLA_X - 1, fine + 1, y, z))
            t = acciaio(f"vite_M5x70_palo_{i}", sposta * s)
            t.punta = sposta * punta(d, (fine, y, z), (1, 0, 0))
            v.append(t)
            i += 1
    y_c = B.taglio_collare / 2 + B.orecchia_collare_s
    xv, zm = B.lunghezza + RO + B.vite_collare_x, B.trave_h / 2
    s = cyl_y(V.m4_foro_passante / 2 - 0.25, -y_c, y_c - B.dado_collare_prof, x=xv, z=zm) \
        + cyl_y(V.m4_testa_d / 2, -y_c - V.m4_testa_h, -y_c, x=xv, z=zm)
    t = acciaio("vite_M4x20_collare", sposta * s)
    t.punta = sposta * punta(V.m4_foro_passante - 0.5, (xv, y_c - B.dado_collare_prof, zm), (0, 1, 0))
    v.append(t)
    return v


def voce_palo(z0, z1):
    return Voce("palo", cyl(R_PALO, z0, z1, -B.lunghezza, 0), (160, 160, 150), 2.7)


def pezzi():
    return [Pezzo("braccio", braccio(), 2), Pezzo("cavallotto_palo", cavallotto(), 3)]
