"""E - Schermo solare a piatti per BME280, con staffa a palo."""
import math

from params import P, Q
from util import Assieme, Pezzo, Voce, box, cyl, polar, ring, rivoluzione, Pos, Rot
from minuteria import PCB, acciaio, inserto
import braccio as BR

S, V = Q.schermo, Q.viteria
ASA = Q.densita.asa
MOD = P["moduli_mm"]["bme280"]
BIANCO = (232, 232, 225)

PEND = math.atan2(S.caduta, S.piatto_re - S.piatto_rc)
TV = round(S.piatto_s / math.cos(PEND), 2)      # spessore verticale: sul cono resta piatto_s
BASE_H = S.base_h
H_PIAZZOLA = S.piazzola_h                        # alza il primo piatto sopra la staffa
H_DIST = S.passo - TV
ANGOLI = tuple(S.tiranti_angoli)
Z_PIATTI = [BASE_H + H_PIAZZOLA + H_DIST + i * S.passo for i in range(S.n_intermedi)]
Z_TETTO = Z_PIATTI[-1] + S.passo
Z_MOD = BASE_H + S.modulo_z                      # centro del modulo
M4 = S.tirante_d


def _cono(ri, z0):
    pts = [(ri, z0), (S.piatto_rc, z0), (S.piatto_re, z0 - S.caduta),
           (S.piatto_re, z0 - S.caduta + TV), (S.piatto_rc, z0 + TV), (ri, z0 + TV)]
    return rivoluzione(pts)


def piatto(z0):
    s = _cono(S.piatto_ri, z0)
    for a in ANGOLI:
        x, y = polar(S.tiranti_r, a)
        s += cyl(S.distanziale_d / 2, z0 - H_DIST, z0 + 0.1, x, y)
        s -= cyl(V.m4_foro_passante / 2, z0 - H_DIST - 1, z0 + TV + 1, x, y)
    return s


def tetto():
    s = _cono(0, Z_TETTO)
    for a in ANGOLI:
        x, y = polar(S.tiranti_r, a)
        s += cyl(S.distanziale_d / 2, Z_TETTO - H_DIST, Z_TETTO + 0.1, x, y)
        s -= cyl(V.inserto_m4_foro / 2, Z_TETTO - H_DIST - 1, Z_TETTO - H_DIST + V.inserto_m4_prof, x, y)
    return s


def _asola(z0, z1):
    return box(0, S.piatto_rc + 30, S.asola_y, S.asola_y + S.cavo_w, z0, z1)


def base():
    """Fondo forato con colonna portamodulo (PCB verticale, inserito dall'alto)."""
    s = cyl(S.piatto_rc, 0, BASE_H)
    for a in ANGOLI:
        x, y = polar(S.tiranti_r, a)
        s += cyl(S.distanziale_d / 2, BASE_H - 0.1, BASE_H + H_PIAZZOLA, x, y)
        s -= cyl(V.m4_foro_passante / 2, -1, BASE_H + H_PIAZZOLA + 1, x, y)
    for x in S.sfiato_x:
        s -= box(x - S.sfiato_w / 2, x + S.sfiato_w / 2, S.sfiato_y[0], S.sfiato_y[1], -1, BASE_H + 1)
    s -= _asola(-1, BASE_H + 1)
    l, p, ps, presa = MOD["l"], MOD["p"], S.modulo_pcb_s, S.modulo_presa
    g, my = Q.tolleranze.accoppiamento, S.montante_y / 2
    for seg in (-1, 1):
        xi, xe = seg * (l / 2 - presa), seg * (l / 2 + g + S.montante_s)
        montante = box(min(xi, xe), max(xi, xe), -my, my, BASE_H - 0.1, Z_MOD + p / 2)
        gx, li = seg * (l / 2 + g), seg * (l / 2 - S.guida_libera)
        montante -= box(min(li, gx), max(li, gx), -(ps + g) / 2, (ps + g) / 2, Z_MOD - p / 2, Z_MOD + p)
        s += montante
    s += box(-l / 2 + presa - 0.1, l / 2 - presa + 0.1, -my, -my + S.traversa_s, BASE_H - 0.1,
             Z_MOD - p / 2 - S.traversa_sotto)
    return s


def modulo():
    pcb, comp = modulo_parti()
    return pcb + comp


def modulo_parti():
    l, p, ps = MOD["l"], MOD["p"], S.modulo_pcb_s
    pcb = box(-l / 2, l / 2, -ps / 2, ps / 2, Z_MOD - p / 2, Z_MOD + p / 2)
    mx, mz = S.comp_margine_l, S.comp_margine_p
    comp = box(-l / 2 + mx, l / 2 - mx, ps / 2, ps / 2 + MOD["h"] - ps, Z_MOD - p / 2 + mz, Z_MOD + p / 2 - mz)
    return pcb, comp


def staffa():
    """Mezza sella + piano che regge lo schermo. Faccia superiore del piano in z = staffa_s."""
    L, t = S.asse_palo, S.staffa_s
    s = BR.sella(1)
    hw = S.staffa_w / 2
    s += box(BR.R_PALO + 4, L, -hw, hw, 0, t) + cyl(S.piatto_rc, 0, t, L, 0)
    s -= cyl(BR.R_PALO + Q.tolleranze.accoppiamento, -1, t + 1)
    for a in ANGOLI:
        x, y = polar(S.tiranti_r, a)
        s -= cyl(V.m4_foro_passante / 2, -1, t + 1, L + x, y)
    s -= Pos(L, 0, 0) * _asola(-1, t + 1)
    x0 = BR.SELLA_X
    cl, ch, cs = S.cuneo_l, S.cuneo_h, S.cuneo_s
    for y0 in (-hw, hw - cs):
        cuneo = box(x0 - 0.1, x0 + cl, y0, y0 + cs, t - 0.1, t + ch)
        cuneo -= Pos(x0 + cl, y0 + cs / 2, t + ch) * Rot(0, 45, 0) * box(-cl, cl, -cs / 2 - 1, cs / 2 + 1, -0.86 * cl, 0.86 * cl)
        s += cuneo
    return s


def costruisci():
    dz = -S.staffa_s                              # lo schermo poggia su z=0, la staffa sta sotto
    sposta = Pos(-S.asse_palo, 0, dz)
    b, m, t, st = base(), piatto(Z_PIATTI[0]), tetto(), staffa()
    voci = [Voce("base_schermo", b, (200, 200, 195), ASA, stampato=True),
            Voce("modulo_bme280", modulo(), PCB, 2.0),
            Voce("tetto_schermo", t, BIANCO, ASA, stampato=True),
            Voce("staffa_schermo", sposta * st, (90, 95, 100), ASA, stampato=True),
            Voce("cavallotto", sposta * BR.cavallotto(), (120, 125, 130), ASA, stampato=True)]
    for i, z in enumerate(Z_PIATTI):
        voci.append(Voce(f"piatto_{i + 1}", piatto(z), BIANCO, ASA, stampato=True))
    z_dado = dz - V.m4_dado_h
    z_cima = Z_TETTO - H_DIST + V.inserto_m4_prof
    for i, a in enumerate(ANGOLI):
        x, y = polar(S.tiranti_r, a)
        voci.append(inserto(f"inserto_M4_{i}", V.inserto_m4_foro, V.inserto_m4_l, x, y, Z_TETTO - H_DIST, M4))
        voci.append(acciaio(f"tirante_M4_{i}", cyl(M4 / 2, z_dado - S.dado_sporgenza, z_cima, x, y)))
        dado = ring(M4 / 2, V.m4_dado_ch / 2, z_dado, dz, x, y)
        voci.append(acciaio(f"dado_M4_{i}", dado))
    voci.append(Voce("palo", cyl(BR.R_PALO, -60, 100, -S.asse_palo, 0), (160, 160, 150), 2.7))
    pezzi = [Pezzo("schermo_tetto", t, 1, "ASA", (180, 0, 0)),
             Pezzo("schermo_piatto", m, S.n_intermedi, "ASA", (180, 0, 0)),
             Pezzo("schermo_base", b, 1),
             Pezzo("staffa_schermo", st, 1)]
    info = {"tirante_M4_mm": round(z_cima - (z_dado - S.dado_sporgenza), 1), "altezza_mm": round(Z_TETTO + TV - (dz - 4), 1),
            "spessore_verticale_cono_mm": TV}
    return pezzi, Assieme("schermo_bme280", voci), info
