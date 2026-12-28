"""D - Velocità vento: rotore a 3 coppe, magneti sul mozzo, reed fisso."""
import math

from params import P, Q, reed_dim
from util import Assieme, Pezzo, Voce, box, cyl, cyl_y, polar, Pos, Rot
import corpo as K
from minuteria import MAGNETE, vite_z

A, M = Q.anemometro, Q.mozzo
ASA = Q.densita.asa
ROSSO = (210, 70, 60)


def _sede_magnete():
    r = Q.magnete_reed.d / 2 + Q.magnete_reed.sede_gioco_r
    semi = Q.magnete_reed.l / 2 + Q.magnete_reed.sede_gioco_l
    x, zc = Q.corpo.reed_raggio, K.Z_MOZZO + r - 0.1
    return cyl_y(r, -semi, semi, x=x, z=zc) + box(x - r, x + r, -semi, semi, K.Z_MOZZO - 1, zc)


def magneti():
    x, zc = Q.corpo.reed_raggio, K.Z_MOZZO + Q.magnete_reed.d / 2 + 0.05
    s = cyl_y(Q.magnete_reed.d / 2, -Q.magnete_reed.l / 2, Q.magnete_reed.l / 2, x=x, z=zc)
    n = A.n_magneti
    return [Voce(f"magnete_reed_{i}", Rot(0, 0, Q.corpo.reed_angolo + i * 360 / n) * s,
                 MAGNETE, Q.densita.neodimio, "rotante") for i in range(n)]


def mozzo():
    s = K.mozzo_base()
    for i in range(3):
        s -= K.sede_braccio(i * 120)
    for i in range(A.n_magneti):
        s -= Rot(0, 0, Q.corpo.reed_angolo + i * 360 / A.n_magneti) * _sede_magnete()
    return s


def braccio_coppa():
    """Braccio + coppa. Faccia del bordo (y = -braccio_y/2) sul piatto: niente supporti."""
    from build123d import Sphere
    r, t, R = A.coppa_d / 2, A.coppa_s, A.raggio_coppe
    w = A.braccio_y / 2
    z0, z1 = K.Z_ATT, K.Z_ATT + M.attacco_h
    zc = (z0 + z1) / 2
    # centro 0,3 mm dietro il piano del bordo: i poli della sfera (degeneri in STL) restano tagliati
    centro = Pos(R, -w - A.coppa_arretro, zc)
    coppa = (centro * Sphere(r)) - (centro * Sphere(r - t))
    coppa &= box(R - r - 1, R + r + 1, -w, r, zc - r - 1, zc + r + 1)
    x_fine = R - r + A.braccio_innesto
    s = box(M.attacco_r + M.tenone_gioco, x_fine, -w, w, z0, z1) + coppa
    s -= centro * Sphere(r - t)
    return s - K.foro_braccio()


def reed_voce():
    d, l = reed_dim()
    rr = Q.corpo.reed_raggio
    zc = K.HT - Q.corpo.ponte_h - (d / 2 + Q.reed.gioco)
    s = cyl_y(d / 2, -l / 2, l / 2, x=rr, z=zc)
    return Voce("reed", Rot(0, 0, Q.corpo.reed_angolo) * s, (60, 160, 200), 3.0)


def _fori_fermareed():
    d, l = reed_dim()
    rr, semi = Q.corpo.reed_raggio, l / 2 + Q.reed.reofori
    return [(rr - Q.corpo.reed_vite_dx, s * (semi + Q.reed.vite_oltre)) for s in (-1, 1)]


def fermareed():
    """Piastrina sotto la sede: chiude il canale senza toccare il reed; asole per i reofori."""
    d, l = reed_dim()
    half = d / 2 + Q.reed.gioco
    rr, semi = Q.corpo.reed_raggio, l / 2 + Q.reed.reofori
    z1 = K.HT - Q.corpo.ponte_h - 2 * half
    R = Q.reed
    z0 = z1 - R.fermo_s
    s = box(rr - half - R.fermo_bordo, rr + half + R.fermo_bordo, -(semi + R.vite_oltre), semi + R.vite_oltre, z0, z1)
    for x, y in _fori_fermareed():
        s += cyl(Q.viteria.m25_foro_passante / 2 + R.fermo_borchia_parete, z0, z1, x, y)
    for x, y in _fori_fermareed():
        s -= cyl(Q.viteria.m25_foro_passante / 2, z0 - 1, z1 + 1, x, y)
    for seg in (-1, 1):
        fine = semi - R.asola_fine
        s -= box(rr - R.asola_w / 2, rr + R.asola_w / 2, min(seg * (l / 2), seg * fine), max(seg * (l / 2), seg * fine), z0 - 1, z1 + 1)
    s &= cyl(K.R_INT - 0.1, z0 - 1, z1 + 1)
    return Rot(0, 0, Q.corpo.reed_angolo) * s


def viti_fermareed():
    d, l = reed_dim()
    z0 = K.HT - Q.corpo.ponte_h - 2 * (d / 2 + Q.reed.gioco) - Q.reed.fermo_s
    out = []
    for i, (x, y) in enumerate(_fori_fermareed()):
        a = math.radians(Q.corpo.reed_angolo)
        xx, yy = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
        out.append(vite_z(f"vite_M2.5x5_reed_{i}", Q.viteria.m25_foro_pilota, Q.viteria.m25_testa_d, Q.viteria.m25_testa_h, xx, yy,
                          z0, Q.viteria.m25_vite_reed_l))
    return out


def prestazioni():
    n, R = A.n_magneti, A.raggio_coppe / 1000
    teorico = lambda k: k * 2 * math.pi * R / n
    nominale = float(P["anemometro"]["mps_per_hz"])
    return {
        "impulsi_per_giro": n, "raggio_coppe_mm": A.raggio_coppe, "fattore_k_ipotizzato": A.fattore_k,
        "mps_per_hz_teorico": round(teorico(A.fattore_k), 3),
        "mps_per_hz_intervallo": [round(teorico(A.fattore_k_min), 3), round(teorico(A.fattore_k_max), 3)],
        "mps_per_hz_parametri": nominale,
        "scostamento_pct": round(100 * (teorico(A.fattore_k) / nominale - 1), 1),
        "hz_a_40_mps": round(40 / nominale, 1),
    }


def costruisci():
    corpo, cop = K.corpo(), K.coperchio_cieco()
    mz, br, fr = mozzo(), braccio_coppa(), fermareed()
    voci = K.voci_fisse(corpo, cop, "coperchio_cieco")
    voci += [reed_voce(), Voce("fermareed", fr, (240, 170, 60), ASA, "fisso", True)] + viti_fermareed()
    voci += K.albero(K.Z_DADO_B - 1.0)
    voci += [Voce("mozzo_rotore", mz, K.ASA_COL, ASA, "rotante", True)] + magneti()
    for i in range(3):
        voci.append(Voce(f"braccio_coppa_{i}", Rot(0, 0, i * 120) * br, ROSSO, ASA, "rotante", True))
        voci.append(K.vite_braccio(f"vite_M3x8_coppa_{i}", i * 120))
    pezzi = [
        Pezzo("corpo_sensore", corpo, 2, "ASA", (180, 0, 0)),
        Pezzo("collare_labirinto", K.collare_labirinto(), 2, "ASA", (180, 0, 0)),
        Pezzo("distanziale_anelli", K.distanziale_anelli(), 2),
        Pezzo("distanziale_dado", K.distanziale_dado(), 4),
        Pezzo("coperchio_cieco", cop, 1),
        Pezzo("fermareed", fr, 1),
        Pezzo("mozzo_rotore", mz, 1, "ASA", (180, 0, 0)),
        Pezzo("braccio_coppa", br, 3, "ASA", (90, 0, 0)),
    ]
    info = prestazioni() | {"barra_M8_mm": round(K.Z_BARRA1 - (K.Z_DADO_B - 1.0), 1)}
    return pezzi, Assieme("anemometro", voci, rotazione_completa=True), info
