"""C - Direzione vento: banderuola bilanciata + AS5600."""
from params import Q
from util import Assieme, Pezzo, Voce, box, cyl, prisma_xz, Pos
from minuteria import dado_m8, rondella, vite_z
import corpo as K

B, M, V = Q.banderuola, Q.mozzo, Q.viteria
ASA = Q.densita.asa
TENONE_X = M.attacco_r + M.tenone_gioco
ARANCIO, BLU = (230, 120, 40), (60, 110, 180)


def mozzo():
    return K.mozzo_base() - K.sede_braccio(0) - K.sede_braccio(180)


def coda():
    z0, z1 = K.Z_ATT, K.Z_ATT + M.attacco_h
    s = box(TENONE_X, B.coda_r, -M.attacco_w / 2, M.attacco_w / 2, z0, z1)
    x0 = B.coda_r - B.pinna_l
    punti = [(x0, z0), (B.coda_r, z0), (B.coda_r, z0 + B.pinna_h), (x0 + B.pinna_l * B.pinna_attacco, z0 + B.pinna_h)]
    s += prisma_xz(punti, -B.pinna_s / 2, B.pinna_s / 2)      # in asse: nessuno squilibrio laterale
    return s - K.foro_braccio()


def naso(lung):
    z0, z1 = K.Z_ATT, K.Z_ATT + M.attacco_h
    s = box(-lung, -TENONE_X, -M.attacco_w / 2, M.attacco_w / 2, z0, z1)
    s += cyl(B.naso_boss_d / 2, z0, z1, -lung, 0)
    s -= cyl(Q.cuscinetto.d_int / 2 + Q.tolleranze.accoppiamento, z0 - 1, z1 + 1, -lung, 0)
    return s - Pos(0, 0, 0) * _foro_180()


def _foro_180():
    return cyl(V.m3_foro_pilota / 2, K.Z_ATT - 1, K.Z_ATT + M.attacco_h + 1, -M.vite_r, 0)


def contrappeso(lung, n):
    """Vite M8 con n rondelle larghe e dado sotto il boss del naso."""
    z0, z1 = K.Z_ATT, K.Z_ATT + M.attacco_h
    v = [vite_z("vite_M8_contrappeso", Q.cuscinetto.d_int, V.m8_testa_d, V.m8_testa_h, -lung, 0, z1,
                B.vite_contrappeso_l, su=False, gruppo="rotante")]
    h = V.m8_rondella_larga_h
    for i in range(n):
        v.append(rondella(f"rondella_contrappeso_{i}", Q.cuscinetto.d_int / 2 + Q.tolleranze.accoppiamento,
                          V.m8_rondella_larga_d / 2, z0 - (i + 1) * h, h, -lung, 0))
    v.append(dado_m8("dado_contrappeso", z0 - n * h - V.m8_dado_h))
    v[-1].solido = Pos(-lung, 0, 0) * v[-1].solido
    return v


def momento_x(voci):
    """Momento statico rispetto all'asse (g*mm) lungo X."""
    return sum(v.solido.volume / 1000 * v.densita * v.solido.center().X for v in voci)


def _parti_sbilancianti(lung, n, coda_s):
    return [Voce("coda", coda_s, ARANCIO, ASA), Voce("naso", naso(lung), BLU, ASA)] + contrappeso(lung, n)


def bilancia():
    """Sceglie il numero di rondelle e la lunghezza del naso che annullano il momento."""
    coda_s = coda()
    for n in range(0, B.rondelle_max + 1):
        lo, hi = B.naso_min, B.naso_max
        f = lambda x: momento_x(_parti_sbilancianti(x, n, coda_s))
        if f(lo) < 0 or f(hi) > 0:
            continue
        for _ in range(30):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if f(m) > 0 else (lo, m)
            if hi - lo < 0.02:
                break
        return round((lo + hi) / 2, 2), n
    raise RuntimeError("banderuola non bilanciabile: rivedere naso_min/naso_max/rondelle_max")


def costruisci():
    lung, n = bilancia()
    corpo, cop = K.corpo(), K.coperchio_as5600()
    mz, cd, ns = mozzo(), coda(), naso(lung)
    voci = K.voci_fisse(corpo, cop, "coperchio_as5600") + K.voci_as5600()
    voci += K.albero(K.Z_PM1 - K.H_INNESTO_BARRA)
    voci += [Voce("mozzo_banderuola", mz, K.ASA_COL, ASA, "rotante", True),
             Voce("coda", cd, ARANCIO, ASA, "rotante", True),
             Voce("naso", ns, BLU, ASA, "rotante", True),
             K.vite_braccio("vite_M3x8_coda", 0), K.vite_braccio("vite_M3x8_naso", 180)]
    voci += contrappeso(lung, n)
    pezzi = [
        Pezzo("corpo_sensore", corpo, 2, "ASA", (180, 0, 0)),
        Pezzo("collare_labirinto", K.collare_labirinto(), 2, "ASA", (180, 0, 0)),
        Pezzo("coperchio_as5600", cop, 1),
        Pezzo("portamagnete", K.portamagnete(), 1),
        Pezzo("telaio_modulo", K.telaio_modulo(), 1),
        Pezzo("dima_centraggio", K.dima_centraggio(), 1, "ASA", (180, 0, 0)),
        Pezzo("distanziale_anelli", K.distanziale_anelli(), 2),
        Pezzo("distanziale_dado", K.distanziale_dado(), 4),
        Pezzo("mozzo_banderuola", mz, 1, "ASA", (180, 0, 0)),
        Pezzo("banderuola_coda", cd, 1),
        Pezzo("banderuola_naso", ns, 1),
    ]
    info = {"naso_mm": lung, "rondelle": n, "barra_M8_mm": round(K.Z_BARRA1 - (K.Z_PM1 - K.H_INNESTO_BARRA), 1)}
    return pezzi, Assieme("direzione_vento", voci, rotazione_completa=True), info
