"""Corpo sensore comune (C e D), coperchi, mozzo rotante e albero."""
import math

from params import P, Q, reed_dim
from util import Voce, box, cyl, hexprism, polar, prisma_xz, ring, Pos, Rot
from minuteria import (ACCIAIO, MAGNETE, PCB, acciaio, cuscinetto, dado_cieco_m8, dado_m8,
                       inserto, rondella, vite_z)

C, M, T, V = Q.corpo, Q.mozzo, Q.tolleranze, Q.viteria
CU = Q.cuscinetto
ASA_COL = (225, 225, 215)
AS = P["moduli_mm"]["as5600"]

# ---------- catena delle quote verticali (z=0: faccia interna del coperchio) ----------
Z_PCB0 = C.standoff
Z_PCB1 = Z_PCB0 + Q.chip_as5600.pcb_h
Z_CHIP = Z_PCB1 + Q.chip_as5600.h
Z_MAG0 = Z_CHIP + Q.magnete_as5600.traferro
Z_MAG1 = Z_MAG0 + Q.magnete_as5600.h
H_FONDO_PORTAMAGNETE = C.portamagnete_fondo
H_INNESTO_BARRA = C.portamagnete_innesto
Z_PM1 = Z_MAG1 + H_FONDO_PORTAMAGNETE + H_INNESTO_BARRA     # cima portamagnete = sotto dado
Z_DADO_B = Z_PM1                                            # dado inferiore
Z_CB0 = Z_DADO_B + V.m8_dado_h + C.distanziale_h            # cuscinetto basso
Z_CB1 = Z_CB0 + CU.b
HT = Z_CB0 + C.interasse_cusc                               # piano superiore del corpo
Z_CA0 = HT - CU.b                                           # cuscinetto alto
Z_MOZZO = HT + C.distanziale_h                              # faccia inferiore del mozzo
Z_MOZZO1 = Z_MOZZO + M.h
Z_GONNA = Z_MOZZO - M.gonna_h
Z_TOP_MOZZO = Z_MOZZO1
R_EST = C.d_est / 2
R_INT = R_EST - C.parete
R_SEDE = (CU.d_est + T.sede_cuscinetto) / 2
R_TUBO = R_SEDE + C.tubo_parete
Z_BOSS0, Z_BOSS1 = C.centraggio_h, C.centraggio_h + C.borchia_h
Z_ATT = Z_MOZZO + M.attacco_z                               # sede bracci: z inferiore
H_PRIGIONE = V.m8_dado_h + C.dado_gioco                            # sede esagonale nel mozzo


def _reed_locale():
    d, l = reed_dim()
    half = d / 2 + Q.reed.gioco
    return d, l, half


def corpo():
    """Guscio con piano superiore, tubo cuscinetti, collare labirinto, sede reed."""
    d, l, half = _reed_locale()
    s = ring(R_INT, R_EST, 0, HT) + cyl(R_EST, HT - C.ponte_h, HT)
    s += cyl(R_TUBO, Z_CB0, HT)
    # sede del reed: due costole sotto il piano, aperte verso il basso
    R = Q.reed
    rr, parete = C.reed_raggio, R.costola_s
    semi = l / 2 + Q.reed.reofori
    z_r0 = HT - C.ponte_h - 2 * half
    reed = None
    for segno in (-1, 1):
        xc = segno * (half + parete / 2)
        costola = box(rr + xc - parete / 2, rr + xc + parete / 2, -semi - R.costola_oltre, semi + R.costola_oltre, z_r0, HT - C.ponte_h)
        reed = costola if reed is None else reed + costola
    for segno in (-1, 1):
        reed += cyl(R.borchia_r, z_r0, HT - C.ponte_h, rr - C.reed_vite_dx, segno * (semi + R.vite_oltre))
    reed = Rot(0, 0, C.reed_angolo) * reed
    s += reed & cyl(R_INT + 0.5, 0, HT)
    for segno in (-1, 1):
        dx, dy = rr - C.reed_vite_dx, semi + R.vite_oltre
        x, y = polar(math.hypot(dx, dy), C.reed_angolo + segno * math.degrees(math.atan2(dy, dx)))
        s -= cyl(V.m25_foro_pilota / 2, z_r0 - 1, z_r0 + R.foro_prof, x, y)
    # borchie per inserti M3 del coperchio
    for a in C.viti_angoli:
        x, y = polar(C.viti_raggio, a)
        xe, ye = polar(R_INT, a)
        br = C.borchia_r
        borchia = cyl(br, Z_BOSS0, Z_BOSS1, x, y) + Pos(0, 0, 0) * Rot(0, 0, a) * box(
            C.viti_raggio, R_INT + 0.5, -br, br, Z_BOSS0, Z_BOSS1)
        # smusso a 45 gradi: il corpo si stampa capovolto e la borchia non ha supporti
        r0 = C.viti_raggio - br
        smusso = prisma_xz([(r0, Z_BOSS1 - 0.1), (R_INT + 0.5, Z_BOSS1 - 0.1), (R_INT + 0.5, Z_BOSS1 + R_INT - r0)], -br, br)
        s += borchia + Rot(0, 0, a) * smusso
        s -= cyl(V.inserto_m3_foro / 2, Z_BOSS0 - 1, Z_BOSS0 + V.inserto_m3_prof, x, y)
    # sedi cuscinetti e passaggio albero
    s -= cyl(R_SEDE, Z_CB0 - 1, Z_CB1)
    s -= cyl(R_SEDE, Z_CA0, HT + 0.01)
    s -= cyl(C.spalla_d / 2, Z_CB1 - 0.1, Z_CA0 + 0.1)
    # sede del collare labirinto (pezzo separato incollato)
    s -= ring(C.collare_innesto_ri - 0.05, C.collare_re + 0.05, HT - C.collare_innesto, HT + 1)
    # intaglio cavo sul bordo inferiore (si chiude col coperchio + silicone)
    s -= Rot(0, 0, C.intaglio_angolo) * box(R_INT - 4, R_EST + 1, -C.cavo_d / 2, C.cavo_d / 2, -1, C.cavo_d + 1)
    # riferimento Nord inciso: freccia + lettera N
    z1 = Z_GONNA - C.nord_sotto_gonna
    z0 = z1 - C.nord_h
    t, w, p = C.nord_tratto, C.nord_w / 2, C.nord_prof
    lf, df, lp = C.nord_freccia_l, C.nord_freccia_dist, C.nord_punta_l
    n = box(0, 2, -w, -w + t, z0, z1) + box(0, 2, w - t, w, z0, z1)
    diag = math.degrees(math.atan2(C.nord_w - t, z1 - z0))
    n += Pos(1, 0, (z0 + z1) / 2) * Rot(diag, 0, 0) * box(-1, 1, -t / 2, t / 2, -(z1 - z0) / 2 + 0.3, (z1 - z0) / 2 - 0.3)
    freccia = box(0, 2, -t / 2, t / 2, z0 - df - lf, z0 - df) \
        + Pos(0, 0, z0 - df) * Rot(45, 0, 0) * box(0, 2, -lp, t / 2, -t, 0) \
        + Pos(0, 0, z0 - df) * Rot(-45, 0, 0) * box(0, 2, -t / 2, lp, -t, 0)
    incisione = (Pos(R_EST - p, 0, 0) * (n + freccia)) - cyl(R_EST - p, z0 - df - lf - 3, z1 + 2)
    s -= Rot(0, 0, C.nord_angolo) * incisione
    return s


def collare_labirinto():
    """Dente del labirinto, incollato sul piano: così il corpo si stampa senza supporti."""
    return ring(C.collare_ri, C.collare_re, HT, HT + C.collare_h) + \
        ring(C.collare_innesto_ri, C.collare_re, HT - C.collare_innesto, HT + 0.01)


def _coperchio_base():
    s = cyl(R_EST, -C.fondo_h, 0)
    spig = ring(C.centraggio_ri, R_INT - T.accoppiamento, 0, C.centraggio_h)
    s += spig
    for a in C.viti_angoli:
        x, y = polar(C.viti_raggio, a)
        s -= Rot(0, 0, a) * box(C.viti_raggio - C.tasca_coperchio_r, R_INT + 1, -C.tasca_coperchio_r, C.tasca_coperchio_r, 0, C.centraggio_h + 1)
        s += cyl(C.piazzola_coperchio_r, -0.1, C.centraggio_h, x, y) & cyl(R_INT - T.accoppiamento, -1, C.centraggio_h)
    for a in C.viti_angoli:
        x, y = polar(C.viti_raggio, a)
        s -= cyl(V.m3_foro_passante / 2, -C.fondo_h - 1, C.centraggio_h + 1, x, y)
        s -= cyl(V.m3_testa_d / 2 + C.lamatura_gioco, -C.fondo_h - 1, -C.fondo_h + C.lamatura_prof, x, y)
    s -= Rot(0, 0, C.intaglio_angolo) * box(R_INT - 4, R_EST + 1, -C.cavo_d / 2, C.cavo_d / 2, 0, C.centraggio_h + 1)
    # costole a interferenza: il coperchio torna sempre nella stessa posizione
    for a in C.costole_angoli:
        x, y = polar(R_INT + C.costole_interferenza - C.costole_r, a)
        s += cyl(C.costole_r, 0, C.centraggio_h, x, y)
    s -= cyl(C.scolo_d / 2, -C.fondo_h - 1, 1, *polar(C.scolo_raggio, C.scolo_angolo))            # scolo condensa
    return s


def viti_modulo_xy():
    x = AS["l"] / 2 + C.regolazione + V.m25_foro_passante / 2 + C.modulo_vite_fuori
    return [(-x, 0), (x, 0)]


def coperchio_as5600():
    """Coperchio col modulo AS5600 su appoggi: corsa di regolazione, poi il telaio lo stringe."""
    s = _coperchio_base()
    g = C.regolazione
    ln, sp = C.modulo_angolo_l, C.modulo_angolo_s
    ox, oy = -Q.chip_as5600.offset_x, -Q.chip_as5600.offset_y
    a, b = AS["l"] / 2 + g, AS["p"] / 2 + g
    for sx in (-1, 1):
        for sy in (-1, 1):
            appoggio = box(min(sx * a, sx * (a - ln)), max(sx * a, sx * (a - ln)),
                           min(sy * b, sy * (b - ln)), max(sy * b, sy * (b - ln)), -0.1, Z_PCB0)
            angolo = box(min(sx * (a + sp), sx * (a - ln)), max(sx * (a + sp), sx * (a - ln)),
                         min(sy * (b + sp), sy * (b - ln)), max(sy * (b + sp), sy * (b - ln)), -0.1,
                         Z_PCB1 - C.modulo_angolo_oltre)
            angolo -= box(-a, a, -b, b, Z_PCB0, Z_PCB1 + 2)
            s += Pos(ox, oy, 0) * (appoggio + angolo)
    for x, y in viti_modulo_xy():
        s += cyl(C.modulo_borchia_r, -0.1, Z_PCB1 - C.modulo_borchia_luce, x, y)
    s -= Pos(ox, oy, 0) * box(-a, a, -b, b, Z_PCB0, Z_PCB1 + 2)
    for x, y in viti_modulo_xy():
        # vite dal basso, testa incassata nel fondo
        s -= cyl(V.m25_foro_passante / 2, -C.fondo_h - 1, Z_PCB1 + 1, x, y)
        s -= cyl(V.m25_testa_d / 2 + C.lamatura_gioco, -C.fondo_h - 1, 0, x, y)
    return s


def telaio_modulo():
    """Cornice che stringe i bordi del modulo; le viti si avvitano dal fondo del coperchio."""
    t = Q.telaio
    z0, z1 = Z_PCB1, Z_PCB1 + t.h
    xi, yi = AS["l"] / 2 - t.sovrapposizione, AS["p"] / 2 - t.sovrapposizione
    xe, ye = xi + t.larghezza, yi + t.larghezza
    s = box(-xe, xe, -ye, ye, z0, z1) - box(-xi, xi, -yi, yi, z0 - 1, z1 + 1)
    r = C.modulo_borchia_r
    for x, y in viti_modulo_xy():
        s += box(min(x, math.copysign(xi, x)), max(x, math.copysign(xi, x)), -r, r, z0, z1) + cyl(r, z0, z1, x, y)
    for x, y in viti_modulo_xy():
        s -= cyl(V.m25_foro_pilota / 2, z0 - 1, z1 + 1, x, y)
    return s


def dima_centraggio():
    """Perno nei due cuscinetti con sede per il SOIC8: porta il chip sull'asse dell'albero."""
    d, ch = Q.dima, Q.chip_as5600
    r = (CU.d_int - d.gioco_d) / 2
    z0, zp = Z_CHIP - d.sede_prof, HT + d.pomello_z
    s = cyl(r, z0, zp) + cyl(d.pomello_d / 2, zp, zp + d.pomello_h)
    hl, hp = ch.l / 2 + d.sede_gioco, ch.p_corpo / 2 + d.sede_gioco
    return s - box(-hl, hl, -hp, hp, z0 - 1, Z_CHIP)


def coperchio_cieco():
    """Coperchio dell'anemometro: nessun modulo."""
    return _coperchio_base()


def portamagnete():
    r = C.portamagnete_r
    s = cyl(r, Z_MAG0, Z_PM1)
    s -= cyl(Q.magnete_as5600.d / 2 + Q.magnete_as5600.sede_gioco, Z_MAG0 - 1, Z_MAG1)
    s -= cyl(CU.d_int / 2 + C.portamagnete_gioco, Z_PM1 - H_INNESTO_BARRA, Z_PM1 + 1)
    return s


def distanziale_anelli():
    """Tubetto fra gli anelli interni dei due cuscinetti."""
    return ring(CU.d_int / 2 + C.foro_barra_gioco, C.distanziale_d / 2 + C.distanziale_gioco, Z_CB1, Z_CA0)


def distanziale_dado():
    """Rondella fra dado e anello interno (quantità 2)."""
    return ring(CU.d_int / 2 + C.foro_barra_gioco, C.distanziale_d / 2 + C.distanziale_gioco, HT, Z_MOZZO)


def mozzo_base():
    """Cappello rotante con labirinto: gonna esterna + gola sul collare + sede dado."""
    g = C.gioco_labirinto
    s = cyl(M.d_est / 2, Z_MOZZO, Z_MOZZO1)
    s += ring(R_EST + g, M.d_est / 2, Z_GONNA, Z_MOZZO + 0.1)
    s -= ring(C.collare_ri - g + C.gola_stretta, C.collare_re + g - C.gola_stretta, Z_MOZZO - 1, HT + C.collare_h + g)
    s -= hexprism(V.m8_dado_ch + C.dado_gioco, Z_MOZZO - 1, Z_MOZZO + H_PRIGIONE)
    s -= cyl(CU.d_int / 2 + C.foro_barra_gioco, Z_MOZZO, Z_TOP_MOZZO + 1)
    return s


def sede_braccio(angolo):
    """Vuoto della sede di un braccio (coppa o banderuola) e foro pilota della vite."""
    g = T.accoppiamento
    vuoto = box(M.attacco_r, M.d_est, -M.attacco_w / 2 - g / 2 - 0.05, M.attacco_w / 2 + g / 2 + 0.05,
                Z_ATT, Z_ATT + M.attacco_h + C.sede_braccio_gioco_h)
    foro = cyl(V.m3_foro_pilota / 2, Z_MOZZO - 1, Z_ATT, M.vite_r, 0) + \
        cyl(V.m3_foro_passante / 2, Z_ATT, Z_MOZZO1 + 1, M.vite_r, 0)
    return Rot(0, 0, angolo) * (vuoto + foro)


def foro_braccio():
    """Foro nel tenone del braccio (autofilettante)."""
    return cyl(V.m3_foro_pilota / 2, Z_ATT - 1, Z_ATT + M.attacco_h + 1, M.vite_r, 0)


def vite_braccio(nome, angolo):
    x, y = polar(M.vite_r, angolo)
    return vite_z(nome, V.m3_foro_pilota, V.m3_testa_d, V.m3_testa_bassa_h, x, y, Z_MOZZO1, V.m3_vite_l, su=False, gruppo="rotante")


Z_BARRA1 = Z_TOP_MOZZO + V.rondella_epdm_h + V.dado_cieco_presa         # rondella EPDM + presa nel dado cieco


def albero(z_basso):
    """Barra filettata M8, dadi e rondella di tenuta."""
    barra = cyl(CU.d_int / 2, z_basso, Z_BARRA1)
    return [acciaio("barra_M8", barra, "rotante"),
            dado_m8("dado_basso", Z_DADO_B),
            dado_m8("dado_mozzo", Z_MOZZO),
            Voce("rondella_EPDM", ring(CU.d_int / 2, V.rondella_epdm_d / 2, Z_TOP_MOZZO, Z_TOP_MOZZO + V.rondella_epdm_h), (30, 30, 30), 1.2, "rotante"),
            dado_cieco_m8("dado_cieco", Z_TOP_MOZZO + V.rondella_epdm_h, Z_BARRA1)]


def voci_fisse(corpo_s, coperchio_s, nome_coperchio):
    v = [Voce("corpo", corpo_s, ASA_COL, Q.densita.asa, stampato=True),
         Voce("collare_labirinto", collare_labirinto(), (240, 170, 60), Q.densita.asa, stampato=True),
         Voce(nome_coperchio, coperchio_s, (170, 180, 190), Q.densita.asa, stampato=True)]
    for i, a in enumerate(C.viti_angoli):
        x, y = polar(C.viti_raggio, a)
        v.append(inserto(f"inserto_M3_{i}", V.inserto_m3_foro, V.inserto_m3_l, x, y, Z_BOSS0, V.m3_foro_pilota))
        v.append(vite_z(f"vite_M3x8_{i}", V.m3_foro_pilota, V.m3_testa_d, V.m3_testa_h, x, y, -C.fondo_h + C.lamatura_prof, V.m3_vite_l))
    v += cuscinetto("cusc_basso", Z_CB0) + cuscinetto("cusc_alto", Z_CA0)
    v.append(Voce("distanziale_anelli", distanziale_anelli(), (240, 170, 60), Q.densita.asa, "rotante", True))
    for n, z in (("distanziale_dado_alto", 0), ("distanziale_dado_basso", Z_CB0 - C.distanziale_h - HT)):
        v.append(Voce(n, Pos(0, 0, z) * distanziale_dado(), (240, 170, 60), Q.densita.asa, "rotante", True))
    return v


def voci_as5600():
    ox, oy = -Q.chip_as5600.offset_x, -Q.chip_as5600.offset_y
    pcb = box(-AS["l"] / 2, AS["l"] / 2, -AS["p"] / 2, AS["p"] / 2, Z_PCB0, Z_PCB1)
    ch = Q.chip_as5600
    chip = box(-ch.l / 2, ch.l / 2, -ch.p_corpo / 2, ch.p_corpo / 2, Z_PCB1, Z_CHIP) + \
        box(-ch.l / 2, ch.l / 2, -ch.p / 2, ch.p / 2, Z_PCB1, Z_PCB1 + ch.piedini_h)
    mag = cyl(Q.magnete_as5600.d / 2, Z_MAG0, Z_MAG1)
    v = [Voce("modulo_as5600", Pos(ox, oy, 0) * pcb, PCB, 2.0),
         Voce("chip_as5600", chip, (40, 40, 45), 2.0),
         Voce("telaio_modulo", telaio_modulo(), (240, 170, 60), Q.densita.asa, stampato=True),
         Voce("magnete_as5600", mag, MAGNETE, Q.densita.neodimio, "rotante"),
         Voce("portamagnete", portamagnete(), (240, 170, 60), Q.densita.asa, "rotante", True)]
    for i, (x, y) in enumerate(viti_modulo_xy()):
        v.append(vite_z(f"vite_M2.5x8_modulo_{i}", V.m25_foro_pilota, V.m25_testa_d, V.m25_testa_h, x, y, 0,
                        C.modulo_vite_l))
    return v
