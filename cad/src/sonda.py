"""F - Cappuccio della sonda capacitiva del terreno."""
from params import P, Q
from util import Assieme, Pezzo, Voce, box, cyl, hexprism, prisma_xz
from minuteria import PCB, OTTONE

S = Q.sonda
MOD = P["moduli_mm"]["sonda_terreno"]
ASA = Q.densita.asa

CAV_X = MOD["p"] + S.cavita_w_gioco
CAV_Y = S.cavita_s
Z_PCB_TOP = S.tappo_h + S.elettronica_l
CAV_Z = Z_PCB_TOP + S.cavo_spazio
H = CAV_Z + S.testa_h
EX, EY = CAV_X / 2 + S.parete, CAV_Y / 2 + S.parete


def cappuccio():
    s = box(-EX, EX, -EY, EY, 0, H)
    # smussi in cima per far scorrere l'acqua
    from build123d import Axis, chamfer
    s = chamfer(s.faces().sort_by(Axis.Z)[-1].edges(), S.smusso)
    s -= box(-CAV_X / 2, CAV_X / 2, -CAV_Y / 2, CAV_Y / 2, -1, CAV_Z)
    s -= cyl(S.pg7_foro / 2, CAV_Z - 1, H + 1)
    z = S.linea_max
    d = S.incisione
    s -= box(-EX - 1, EX + 1, -EY - 1, EY + 1, z, z + S.linea_h) - \
        box(-EX + d, EX - d, -EY + d, EY - d, z - 1, z + 3)
    # freccia sopra la linea: indica verso il terreno ("non interrare oltre")
    w, (zb, za) = S.freccia_w / 2, S.freccia_z
    s -= prisma_xz([(-w, z + za), (w, z + za), (0, z + zb)], -EY - 1, -EY + d)
    return s


def mezzo_tappo(lato=1):
    """Due metà identiche ai lati del PCB, da sigillare con silicone."""
    g = Q.tolleranze.accoppiamento
    y0, y1 = S.pcb_s / 2 + g / 2, CAV_Y / 2 - g
    return box(-CAV_X / 2 + g, CAV_X / 2 - g, min(lato * y0, lato * y1), max(lato * y0, lato * y1), 0, S.tappo_h)


def sonda_dummy():
    z0 = Z_PCB_TOP - MOD["l"]
    pcb = box(-MOD["p"] / 2, MOD["p"] / 2, -S.pcb_s / 2, S.pcb_s / 2, z0, Z_PCB_TOP)
    mg = S.comp_margine
    comp = box(-MOD["p"] / 2 + mg, MOD["p"] / 2 - mg, S.pcb_s / 2, S.pcb_s / 2 + MOD["h"] - S.pcb_s,
               S.tappo_h + S.comp_sopra_tappo, Z_PCB_TOP)
    jst = box(-S.jst_l / 2, S.jst_l / 2, -S.jst_p / 2, S.jst_p / 2, Z_PCB_TOP, Z_PCB_TOP + S.jst_h)
    return pcb + comp + jst


def pressacavo_dummy():
    s = hexprism(S.pg7_d - S.pg7_esagono_gioco, H, H + S.pg7_h) + cyl(S.pg7_foro / 2 - 0.01, CAV_Z, H)
    s -= cyl(S.cavo_d / 2, CAV_Z - 1, H + 20)
    return s


def costruisci():
    c, t = cappuccio(), mezzo_tappo(1)
    voci = [Voce("cappuccio", c, (225, 225, 215), ASA, stampato=True),
            Voce("sonda", sonda_dummy(), PCB, 2.0),
            Voce("mezzo_tappo_a", t, (240, 170, 60), ASA, stampato=True),
            Voce("mezzo_tappo_b", mezzo_tappo(-1), (240, 170, 60), ASA, stampato=True),
            Voce("pressacavo_PG7", pressacavo_dummy(), OTTONE, 1.4),
            Voce("cavo", cyl(S.cavo_d / 2, Z_PCB_TOP + S.jst_h, H + 25), (30, 30, 30), 1.5)]
    pezzi = [Pezzo("sonda_cappuccio", c, 1, "ASA", (180, 0, 0)), Pezzo("sonda_mezzo_tappo", t, 2, "PETG")]
    info = {"parte_sensibile_libera_mm": round(MOD["l"] - Z_PCB_TOP, 1), "altezza_mm": H}
    return pezzi, Assieme("sonda_terreno", voci), info
