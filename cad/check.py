#!/usr/bin/env python
"""Controlli sulla geometria reale ed esportazione. Exit code 1 se un controllo fallisce.

    python cad/check.py            tutti i controlli, esportazione e render
    python cad/check.py --no-render
"""
import math
import shutil
import sys
import time
from pathlib import Path

CAD = Path(__file__).resolve().parent
sys.path.insert(0, str(CAD / "src"))

import numpy as np
import trimesh
from build123d import Compound, Mesher, Pos, Rot, export_step, export_stl

import params
from params import Q
import registro
import viste
from util import box, cyl

OUT = CAD / "out"
errori = []
TOL_VOL = 0.5          # mm3: sotto è rumore numerico
# pezzi interni (non pareti esterne): escluse dal controllo spessore
PEZZI_INTERNI = {"distanziale_anelli", "distanziale_dado", "portamagnete", "collare_labirinto"}


def esito(ok, testo):
    print(("  ok   " if ok else "  FAIL ") + testo)
    if not ok:
        errori.append(testo)


def vol_comune(a, b):
    r = a & b
    if r is None:
        return 0.0
    return sum(s.volume for s in r.solids())


def bb_vicini(a, b, margine=0.0):
    x, y = a.bounding_box(), b.bounding_box()
    return all(getattr(x.min, k) - margine <= getattr(y.max, k) and getattr(y.min, k) - margine <= getattr(x.max, k)
               for k in "XYZ")


def esporta(pezzi, assiemi):
    if OUT.exists():
        shutil.rmtree(OUT, ignore_errors=True)
    for d in ("step", "stl", "3mf"):
        (OUT / d).mkdir(parents=True, exist_ok=True)
    mesh = {}
    for n, p in pezzi.items():
        s = viste.orienta(p)
        export_step(s, OUT / "step" / f"{n}.step")
        export_stl(s, OUT / "stl" / f"{n}.stl", tolerance=0.02, angular_tolerance=0.15)
        m3 = Mesher()
        m3.add_shape(s, linear_deflection=0.02, angular_deflection=0.15)
        m3.write(OUT / "3mf" / f"{n}.3mf")
        mesh[n] = trimesh.load_mesh(OUT / "stl" / f"{n}.stl")
    for n, a in assiemi.items():
        export_step(Compound(children=[v.solido for v in a.voci]), OUT / "step" / f"assieme_{n}.step")
    return mesh


def controlla_pezzi(pezzi, mesh):
    print("\n[pezzi] solidi validi, mesh chiuse, volume di stampa")
    vx, vy, vz = params.VOLUME
    for n, p in pezzi.items():
        solidi = p.solido.solids()
        m = mesh[n]
        ok_s = p.solido.is_valid and len(solidi) == 1
        ok_m = m.is_watertight and m.is_winding_consistent and m.body_count == 1 and m.volume > 0
        pts = m.vertices[:, :2]
        migliore = None
        for ang in range(0, 180, 3):
            a = math.radians(ang)
            r = pts @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
            ex, ey = np.ptp(r, axis=0)
            if ex <= vx and ey <= vy:
                migliore = (ang, ex, ey)
                break
        h = float(np.ptp(m.vertices[:, 2]))
        ok_v = migliore is not None and h <= vz
        dim = f"{migliore[1]:.0f}x{migliore[2]:.0f}x{h:.0f} a {migliore[0]} gradi" if migliore else "NON ENTRA"
        esito(ok_s and ok_m and ok_v, f"{n:22s} solidi={len(solidi)} mesh_chiusa={ok_m} ingombro={dim}")


def controlla_pareti(pezzi, mesh):
    minimo = Q.tolleranze.parete_min
    print(f"\n[pareti] spessore >= {minimo} mm (raggi lungo la normale fra facce opposte)")
    for n, m in mesh.items():
        if n in PEZZI_INTERNI:
            print(f"  --   {n:22s} pezzo interno, non controllato")
            continue
        punti, facce = trimesh.sample.sample_surface(m, 20000, seed=1)
        nrm = m.face_normals[facce]
        orig = punti - nrm * 1e-3
        loc, raggi, tri = m.ray.intersects_location(orig, -nrm, multiple_hits=False)
        t = np.linalg.norm(loc - orig[raggi], axis=1) + 1e-3
        opposte = np.einsum("ij,ij->i", nrm[raggi], m.face_normals[tri]) < -0.9
        t, p = t[opposte], punti[raggi][opposte]
        sottili = t < minimo - 0.06
        testo = f"{n:22s} campioni={len(t)} minimo={t.min():.2f} sotto_soglia={int(sottili.sum())}"
        if sottili.sum() > 4:
            c = p[sottili]
            testo += f"  zona z(stampa) {c[:,2].min():.1f}..{c[:,2].max():.1f} es. {np.round(c[np.argmin(t[sottili])],1)}"
        esito(sottili.sum() <= 4, testo)


def controlla_interferenze(assiemi):
    print("\n[interferenze] intersezione fra tutti gli elementi di ogni assieme")
    for n, a in assiemi.items():
        trovate, coppie = [], 0
        for i, x in enumerate(a.voci):
            for y in a.voci[i + 1:]:
                if not bb_vicini(x.solido, y.solido):
                    continue
                coppie += 1
                v = vol_comune(x.solido, y.solido)
                if v > TOL_VOL:
                    trovate.append(f"{x.nome} / {y.nome}: {v:.1f} mm3")
        esito(not trovate, f"{n:18s} coppie verificate={coppie} interferenze={len(trovate)}")
        for t in trovate:
            print("         " + t)


def corona(solido):
    """(r_min, r_max, z_min, z_max) rispetto all'asse Z: non cambia ruotando il solido."""
    v, t = solido.tessellate(0.1, 0.3)
    p = np.array([(q.X, q.Y, q.Z) for q in v])
    centri = p[np.array(t)].mean(axis=1)
    r = np.hypot(*np.vstack([p, centri])[:, :2].T)
    if solido.distance_to(cyl(0.01, p[:, 2].min(), p[:, 2].max())) < 0.01:
        rmin = 0.0
    else:
        rmin = float(r.min())
    return rmin, float(r.max()), float(p[:, 2].min()), float(p[:, 2].max())


def controlla_rotazione(assiemi, passo=10):
    gioco = Q.tolleranze.gioco_mobile
    margine = gioco + 1.5
    print(f"\n[rotazione] distanza parti rotanti - fisse >= {gioco} mm, ogni {passo} gradi")
    for n, a in assiemi.items():
        if not a.rotazione_completa:
            continue
        fissi = [(f, corona(f.solido)) for f in a.gruppo("fisso")]
        minimo, dove, calcoli = 1e9, "", 0
        for r in a.gruppo("rotante"):
            c = corona(r.solido)
            # coppie che possono avvicinarsi a meno di `margine` durante la rotazione
            vicini = [f for f, d in fissi if c[0] <= d[1] + margine and d[0] <= c[1] + margine
                      and c[2] <= d[3] + margine and d[2] <= c[3] + margine]
            if not vicini:
                continue
            tondo = c[1] - c[0] < 15 and r.nome.startswith(
                ("barra", "distanziale", "rondella_EPDM", "cusc", "portamagnete", "magnete_as"))
            for ang in ([0] if tondo else range(0, 360, passo)):
                s = Rot(0, 0, ang) * r.solido
                for f in vicini:
                    if not bb_vicini(s, f.solido, margine):
                        continue
                    d = s.distance_to(f.solido)
                    calcoli += 1
                    if d < minimo:
                        minimo, dove = d, f"{r.nome} / {f.nome} a {ang} gradi"
        esito(minimo >= gioco - 0.01, f"{n:18s} distanza minima={minimo:.2f} mm ({dove}), {calcoli} distanze calcolate")


def controlla_bilanciamento(assiemi):
    print("\n[bilanciamento] momento statico delle parti rotanti attorno all'asse (volumi x densità)")
    for n, limite in (("direzione_vento", 30.0), ("anemometro", 15.0)):
        if n not in assiemi:
            continue
        m = np.zeros(2)
        massa = 0.0
        for v in assiemi[n].gruppo("rotante"):
            mv = v.solido.volume / 1000 * v.densita
            c = v.solido.center()
            m += mv * np.array([c.X, c.Y])
            massa += mv
        res = float(np.hypot(*m))
        esito(res <= limite, f"{n:18s} massa={massa:.0f} g baricentro a {res / massa:.3f} mm "
              f"dall'asse, squilibrio={res:.1f} g*mm (limite {limite:.0f})")


def raggi_bloccati(solidi, origini, direzioni):
    """Quota dei raggi (origine x direzione) che colpiscono almeno un solido."""
    tri = []
    for s in solidi:
        v, t = s.tessellate(0.1, 0.3)
        tri.append(trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=False))
    m = trimesh.util.concatenate(tri)
    o = np.repeat(origini, len(direzioni), axis=0)
    d = np.tile(direzioni, (len(origini), 1))
    return float(m.ray.intersects_any(o, d).mean())


def emisfero(el_min=0.0, n_az=72, elevazioni=(0, 5, 10, 20, 30, 45, 60, 75, 89)):
    out = []
    for el in elevazioni:
        if el < el_min:
            continue
        for k in range(n_az):
            a, e = 2 * math.pi * k / n_az + 0.011, math.radians(el)
            out.append((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
    return np.array(out)


def controlla_acqua(assiemi):
    print("\n[acqua/sole] nessuna linea di vista dall'alto o in orizzontale verso le parti da proteggere")
    import corpo as K
    for n in ("direzione_vento", "anemometro"):
        if n not in assiemi:
            continue
        a = assiemi[n]
        hub = next(v for v in a.voci if v.nome.startswith("mozzo"))
        sol = [a.voce("corpo").solido, a.voce("collare_labirinto").solido, hub.solido] + [a.voce(x).solido for x in
                                                      ("barra_M8", "dado_mozzo", "dado_cieco", "rondella_EPDM")]
        ang = np.linspace(0, 2 * math.pi, 24, endpoint=False) + 0.05
        orig = np.array([(r * math.cos(t), r * math.sin(t), K.HT + 0.05) for r in (7.5, 10.5) for t in ang])
        q = raggi_bloccati(sol, orig, emisfero())
        sovrapp = K.HT - hub.solido.bounding_box().min.Z
        esito(q == 1.0 and sovrapp >= 5, f"{n:18s} cuscinetto alto schermato={100 * q:.1f}% "
              f"sovrapposizione gonna={sovrapp:.1f} mm")
    if "schermo_bme280" in assiemi:
        a = assiemi["schermo_bme280"]
        sol = [v.solido for v in a.voci if v.stampato and v.nome.startswith(("piatto", "tetto"))]
        bb = a.voce("modulo_bme280").solido.bounding_box()
        orig = np.array([(x, y, z) for x in (bb.min.X - 0.1, 0, bb.max.X + 0.1)
                         for y in (bb.min.Y - 0.1, bb.max.Y + 0.1)
                         for z in (bb.min.Z, bb.center().Z, bb.max.Z + 0.1)])
        q = raggi_bloccati(sol, orig, emisfero())
        esito(q == 1.0, f"schermo_bme280     modulo schermato da raggi con elevazione >= 0: {100 * q:.2f}%")
    if "sonda_terreno" in assiemi:
        a = assiemi["sonda_terreno"]
        sol = [a.voce(x).solido for x in ("cappuccio", "pressacavo_PG7", "cavo")]
        import sonda
        orig = np.array([(x, y, z) for x in (-8, 0, 8) for y in (2.5,) for z in (8, 25, sonda.Z_PCB_TOP + 5)])
        q = raggi_bloccati(sol, orig, emisfero())
        esito(q == 1.0, f"sonda_terreno      elettronica schermata dall'alto e di lato: {100 * q:.2f}%")


def libero(nome, percorso, ostacoli):
    v = sum(vol_comune(percorso, o) for o in ostacoli)
    esito(v <= TOL_VOL, f"{nome:52s} ostruzione={v:.1f} mm3")


def controlla_montaggio(assiemi):
    print("\n[montaggio] percorsi di inserimento liberi (volume spazzato contro il pezzo che riceve)")
    import corpo as K
    r = Q.cuscinetto.d_est / 2
    if {"direzione_vento", "anemometro"} & set(assiemi):
        a = assiemi.get("direzione_vento") or assiemi["anemometro"]
        c = a.voce("corpo").solido + a.voce("collare_labirinto").solido
        libero("cuscinetto alto infilato dall'alto", cyl(r, K.Z_CA0 + 0.01, K.HT + 40), [c])
        libero("cuscinetto basso infilato dal basso", cyl(r, -40, K.Z_CB1 - 0.01), [c])
        d = Q.corpo.cavo_d - 0.1
        cavo = Rot(0, 0, Q.corpo.intaglio_angolo) * (Pos(K.R_INT - 3, 0, d / 2 + 0.05) * Rot(0, 90, 0) * cyl(d / 2, 0, 20))
        libero("cavo nell'intaglio a coperchio chiuso", cavo, [c] + [v.solido for v in a.voci if v.nome.startswith("coperchio")])
    if "direzione_vento" in assiemi:
        a = assiemi["direzione_vento"]
        bb = a.voce("modulo_as5600").solido.bounding_box()
        percorso = box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z + 0.01, bb.max.Z + 30)
        libero("modulo AS5600 appoggiato dall'alto sul coperchio", percorso, [a.voce("coperchio_as5600").solido])
        aria = a.voce("magnete_as5600").solido.bounding_box().min.Z - a.voce("chip_as5600").solido.bounding_box().max.Z
        m, ch = a.voce("magnete_as5600").solido.center(), a.voce("chip_as5600").solido.center()
        ecc = math.hypot(m.X - ch.X, m.Y - ch.Y)
        g = Q.magnete_as5600
        esito(g.traferro_min <= aria <= g.traferro_max, f"traferro magnete-chip AS5600 = {aria:.2f} mm")
        esito(ecc <= g.disassamento_max, f"disassamento nominale magnete-chip = {ecc:.3f} mm")
        alto = a.voce("chip_as5600").solido.bounding_box().max.Z - a.voce("modulo_as5600").solido.bounding_box().min.Z
        h = params.P["moduli_mm"]["as5600"]["h"]
        esito(alto <= h, f"PCB + chip AS5600 = {alto:.2f} mm entro moduli_mm.as5600.h = {h}")
        peggiore = Q.tolleranze.accoppiamento + (Q.tolleranze.accoppiamento + 0.05)
        print(f"  nota disassamento nel caso peggiore dei giochi (centraggio + tasca) = {peggiore:.2f} mm "
              f"> {g.disassamento_max}: centrare il modulo prima di stringere le viti")
    if "anemometro" in assiemi:
        a = assiemi["anemometro"]
        c, reed = a.voce("corpo").solido, a.voce("reed").solido
        bb = reed.bounding_box()
        percorso = box(bb.min.X + 0.01, bb.max.X - 0.01, bb.min.Y, bb.max.Y, -40, bb.max.Z - 0.01)
        libero("reed appoggiato dal basso nella sede", percorso, [c])
        dmin = min(reed.distance_to(c), reed.distance_to(a.voce("fermareed").solido))
        esito(dmin >= Q.reed.gioco - 0.01, f"reed non stretto: distanza minima da sede e fermo = {dmin:.2f} mm")
        for v in a.voci:
            if v.nome.startswith("vite_M2.5x5_reed"):
                p = v.solido.center()
                z = v.solido.bounding_box().min.Z
                libero(f"cacciavite sotto {v.nome}", cyl(2.4, -40, z - 0.01, p.X, p.Y), [c])
        mag = a.voce("magnete_reed_0").solido
        dist = min((Rot(0, 0, k) * mag).distance_to(reed) for k in range(-10, 11, 2))
        print(f"  nota distanza minima magnete-reed = {dist:.2f} mm (campo di intervento del reed NON noto)")
        n = sum(v.nome.startswith("magnete_reed") for v in a.voci)
        esito(n == Q.anemometro.n_magneti, f"impulsi per giro = {n}")
    if "schermo_bme280" in assiemi:
        a = assiemi["schermo_bme280"]
        import schermo
        percorso = []
        for parte in schermo.modulo_parti():
            bb = parte.bounding_box()
            percorso.append(box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z + 0.01, bb.max.Z + 60))
        libero("modulo BME280 infilato dall'alto nelle guide", percorso[0] + percorso[1], [a.voce("base_schermo").solido])
    if "sonda_terreno" in assiemi:
        a = assiemi["sonda_terreno"]
        import sonda
        bb = a.voce("sonda").solido.bounding_box()
        perc = sonda.sonda_dummy()
        for dz in range(10, 90, 10):
            perc += Pos(0, 0, -dz) * sonda.sonda_dummy()
        libero("sonda infilata dal basso nel cappuccio", perc, [a.voce("cappuccio").solido])
        esito(bb.min.Z < -30, f"parte sensibile fuori dal cappuccio = {-bb.min.Z:.0f} mm")


def main():
    sys.stdout.reconfigure(line_buffering=True, encoding="utf-8", errors="replace")
    t0 = time.time()
    pezzi, assiemi, info = registro.costruisci_tutto()
    print("Gruppi:", ", ".join(assiemi))
    for n, i in info.items():
        print(f"  {n}: {i}")
    mesh = esporta(pezzi, assiemi)
    print(f"  (costruzione ed esportazione: {time.time() - t0:.0f} s)")
    for passo, argomenti in ((controlla_pezzi, (pezzi, mesh)), (controlla_pareti, (pezzi, mesh)),
                             (controlla_interferenze, (assiemi,)), (controlla_rotazione, (assiemi,)),
                             (controlla_bilanciamento, (assiemi,)), (controlla_acqua, (assiemi,)),
                             (controlla_montaggio, (assiemi,))):
        t0 = time.time()
        passo(*argomenti)
        print(f"  ({time.time() - t0:.0f} s)")
    if "--no-render" not in sys.argv:
        fatti = viste.tutte(assiemi, pezzi, OUT / "render")
        print(f"\n[render] {len(fatti)} PNG in {OUT / 'render'}")
    print(f"\nQuote da confermare: {len(params.da_confermare())} (cad/quote_cad.yaml e config/parametri.yaml)")
    for nome, valore, fonte in params.da_confermare():
        print(f"  {nome} = {valore}  [{fonte}]")
    print("ESITO:", "FALLITO (%d controlli)" % len(errori) if errori else "tutti i controlli superati")
    return 1 if errori else 0


if __name__ == "__main__":
    sys.exit(main())
