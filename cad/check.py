#!/usr/bin/env python
"""Controlli sulla geometria reale ed esportazione. Exit code 1 se un controllo fallisce.

    python cad/check.py            tutti i controlli, esportazione e render
    python cad/check.py --no-render
    python cad/check.py --solo base    solo quel gruppo (nome come in src/registro.py)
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
from paralleli import bb_vicini, esecutore, processi, render_uno, rotazione_angolo
from util import box, cyl, cyl_y

OUT = CAD / "out"
errori = []
TOL_VOL = 0.5          # mm3: sotto è rumore numerico
# pezzi interni (non pareti esterne): escluse dal controllo spessore
PEZZI_INTERNI = {"dima_centraggio", "distanziale_anelli", "distanziale_dado", "portamagnete", "collare_labirinto"}


def esito(ok, testo):
    print(("  ok   " if ok else "  FAIL ") + testo)
    if not ok:
        errori.append(testo)


def vol_comune(a, b):
    r = a & b
    if r is None:
        return 0.0
    return sum(s.volume for s in r.solids())


def esporta(pezzi, assiemi, pulisci=True):
    if pulisci and OUT.exists():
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
        piatto = (m.face_normals[:, 2] < -0.999) & (m.triangles_center[:, 2] < m.bounds[0][2] + 0.05)
        appoggio = float(m.area_faces[piatto].sum()) / 100
        ok_a = appoggio >= Q.tolleranze.appoggio_min_cm2
        esito(ok_s and ok_m and ok_v and ok_a,
              f"{n:22s} solidi={len(solidi)} mesh_chiusa={ok_m} ingombro={dim} appoggio={appoggio:.1f} cm2")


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
        ingombri = [v.solido.bounding_box() for v in a.voci]
        for i, x in enumerate(a.voci):
            for j in range(i + 1, len(a.voci)):
                y = a.voci[j]
                # parti comprate fra loro (scheda, fasci di cavi) e contatti dichiarati
                if (x.gruppo == y.gruppo and x.gruppo in ("scheda", "cavo")) or frozenset((x.nome, y.nome)) in a.contatti:
                    continue
                p, q = ingombri[i], ingombri[j]
                if not all(getattr(p.min, k) <= getattr(q.max, k) and getattr(q.min, k) <= getattr(p.max, k)
                           for k in "XYZ"):
                    continue
                coppie += 1
                v = vol_comune(x.solido, y.solido)
                if v > TOL_VOL:
                    trovate.append(f"{x.nome} / {y.nome}: {v:.1f} mm3")
        esito(not trovate, f"{n:18s} coppie verificate={coppie} interferenze={len(trovate)}")
        for t in trovate:
            print("         " + t)


SENZA_SBALZI = ("tetto", "fermo_pannello")


def controlla_sbalzi(mesh):
    print("\n[sbalzi] nessuna faccia orizzontale rivolta in basso sopra la lastra (labbri smussati)")
    base = Q.tetto.spessore
    for n in SENZA_SBALZI:
        if n not in mesh:
            continue
        m = mesh[n]
        giu = (m.face_normals[:, 2] < -0.9) & (m.triangles_center[:, 2] > base + 0.5)
        area = float(m.area_faces[giu].sum()) / 100
        # restano solo i cieli delle tacche di scolo
        limite = 1.0 if n == "tetto" else 0.1
        esito(area <= limite, f"{n:22s} area in sbalzo={area:.2f} cm2 (limite {limite})")


def controlla_viti(assiemi):
    print(f"\n[viti] almeno {Q.viteria.vite_margine_punta} mm liberi davanti alla punta di ogni vite")
    for n, a in assiemi.items():
        viti = [v for v in a.voci if v.punta is not None]
        ingombri = [v.solido.bounding_box() for v in a.voci]
        tocca = []
        for v in viti:
            p = v.punta.bounding_box()
            for o, q in zip(a.voci, ingombri):
                if o is v or not all(getattr(p.min, k) <= getattr(q.max, k) and getattr(q.min, k) <= getattr(p.max, k)
                                     for k in "XYZ"):
                    continue
                x = vol_comune(v.punta, o.solido)
                if x > 0.2:
                    tocca.append(f"{v.nome} -> {o.nome}: {x:.1f} mm3")
        esito(not tocca, f"{n:18s} viti controllate={len(viti)} punte che toccano={len(tocca)}")
        for t in tocca:
            print("         " + t)


def controlla_rotazione(assiemi, pool, passo=10):
    gioco = Q.tolleranze.gioco_mobile
    print(f"\n[rotazione] distanza parti rotanti - fisse >= {gioco} mm, ogni {passo} gradi")
    nomi = [n for n, a in assiemi.items() if a.rotazione_completa]
    esiti = list(pool.map(rotazione_angolo, [(n, ang) for n in nomi for ang in range(0, 360, passo)]))
    for n in nomi:
        suoi = [e for e in esiti if e[0] == n]
        _, minimo, _, dove, _ = min(suoi, key=lambda e: (e[1], e[2]))
        calcoli = sum(e[4] for e in suoi)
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


def gioco_laterale(mobile, fisso, asse):
    """Spostamento lungo l'asse (nei due versi) che il solido può fare prima di toccare l'altro."""
    giochi = []
    for verso in (-1, 1):
        lo, hi = 0.0, 2.0
        for _ in range(12):
            meta = (lo + hi) / 2
            d = [verso * meta if k == asse else 0 for k in range(2)]
            lo, hi = (lo, meta) if vol_comune(Pos(d[0], d[1], 0) * mobile, fisso) > 1e-4 else (meta, hi)
        giochi.append(lo)
    return min(giochi)


def controlla_centraggio(assiemi):
    if "direzione_vento" not in assiemi:
        return
    print("\n[centraggio] AS5600 sull'asse dell'albero, con dima infilata nei cuscinetti")
    import corpo as K
    a = assiemi["direzione_vento"]
    dima = K.dima_centraggio()
    coperchio, telaio, modulo, chip = (a.voce(n).solido for n in
                                       ("coperchio_as5600", "telaio_modulo", "modulo_as5600", "chip_as5600"))
    anelli = [a.voce(f"cusc_{q}_int").solido for q in ("alto", "basso")]
    # il tubetto fra gli anelli si monta prima del centraggio: la dima deve attraversarlo
    tubetto = a.voce("distanziale_anelli").solido
    fissi = [a.voce(n).solido for n in ("corpo", "collare_labirinto", "cusc_alto_est", "cusc_basso_est")]
    ostacoli = fissi + anelli + [tubetto, coperchio, telaio, chip, modulo]
    perc = [Pos(0, 0, dz) * dima for dz in range(0, 81, 5)]
    v = max(sum(vol_comune(p, o) for o in ostacoli if bb_vicini(p, o)) for p in perc)
    esito(v <= TOL_VOL, f"dima infilata dall'alto fino al chip: ostruzione massima={v:.1f} mm3")

    # gioco radiale peggiore, termine per termine, riportato al piano del chip.
    # Il chip sta sotto il cuscinetto basso: giochi in versi opposti nei due cuscinetti si amplificano
    # del fattore 1 + 2*L/s (s = interasse, L = cuscinetto basso - chip), misurati sull'assieme.
    centro = lambda nome: a.voce(nome).solido.bounding_box().center().Z
    s = centro("cusc_alto_int") - centro("cusc_basso_int")
    L = centro("cusc_basso_int") - chip.bounding_box().max.Z
    leva = 1 + 2 * L / s
    sede = math.hypot(*(gioco_laterale(chip, dima, k) for k in (0, 1)))
    interno = Q.cuscinetto.gioco_radiale
    perno = min(dima.distance_to(x) for x in anelli) + interno
    barra = (Q.cuscinetto.d_int - Q.dima.barra_d_min) / 2 + interno
    termini = {"sede sul chip": sede, "dima nei cuscinetti": perno * leva, "albero nei cuscinetti": barra * leva,
               "rimontaggio coperchio": Q.corpo.centraggio_residuo}
    somma = sum(termini.values())
    rss = math.sqrt(sum(x * x for x in termini.values()))
    dettaglio = ", ".join(f"{k} {x:.3f}" for k, x in termini.items())
    esito(somma <= Q.magnete_as5600.disassamento_max,
          f"disassamento residuo, somma dei casi peggiori={somma:.3f} mm (quadratico {rss:.3f}) "
          f"limite {Q.magnete_as5600.disassamento_max}")
    print(f"       interasse={s:.1f} L={L:.1f} leva={leva:.2f}; {dettaglio}")

    # corsa di regolazione: deve coprire l'errore di posizione del chip
    richiesta = Q.chip_as5600.offset_tol
    ostr = 0.0
    for dx in (-richiesta, 0, richiesta):
        for dy in (-richiesta, 0, richiesta):
            m = Pos(dx, dy, 0) * modulo
            ostr = max(ostr, vol_comune(m, coperchio) + vol_comune(m, telaio))
    corsa = min(gioco_laterale(modulo, coperchio, k) for k in (0, 1))
    esito(ostr <= TOL_VOL and corsa >= richiesta,
          f"modulo regolabile di +/-{richiesta} mm in x e y: corsa libera={corsa:.2f} mm ostruzione={ostr:.1f} mm3")
    # il telaio appoggia sul PCB su tutti i lati anche a fine corsa
    appoggio = []
    for dx, dy in ((-corsa, 0), (corsa, 0), (0, -corsa), (0, corsa)):
        su = Pos(dx, dy, 0.05) * modulo
        r = su & telaio
        parti = r.solids() if r is not None else []
        area = sum(s.volume for s in parti) / 0.05
        bb = [s.bounding_box() for s in parti]
        lati = bb and min(b.min.X for b in bb) < -5 and max(b.max.X for b in bb) > 5 \
            and min(b.min.Y for b in bb) < -5 and max(b.max.Y for b in bb) > 5
        appoggio.append((area, bool(lati)))
    esito(all(x > 20 and l for x, l in appoggio),
          f"telaio appoggiato sul PCB a fine corsa: area minima={min(x for x, _ in appoggio):.0f} mm2")
    for x, y in K.viti_modulo_xy():
        libero(f"cacciavite dal fondo, vite del telaio x={x:+.1f}",
               cyl(Q.viteria.m25_testa_d / 2, -40, -Q.corpo.fondo_h - 0.01, x, y), [coperchio])


def controlla_costole(assiemi):
    print("\n[costole] interferenza voluta fra coperchio e corpo (centraggio ripetibile)")
    for n, nome in (("direzione_vento", "coperchio_as5600"), ("anemometro", "coperchio_cieco")):
        if n in assiemi:
            v = vol_comune(assiemi[n].voce("corpo").solido, assiemi[n].voce(nome).solido)
            esito(0.05 < v <= TOL_VOL, f"{nome:20s} volume di interferenza={v:.2f} mm3")


def controlla_base(assiemi):
    if "base" not in assiemi:
        return
    print("\n[base] scheda, inserimenti, estrazione batteria, tenuta, tetto")
    import base as BS
    B, M = Q.base, BS.MEC
    a = assiemi["base"]
    s = lambda n: a.voce(n).solido

    # 1. lo STEP è al posto giusto: faccia superiore a z = 0, stessi X/Y, fori M3 coincidenti
    solidi, lastra = BS.scheda_step()
    bb = lastra.bounding_box()
    ok = abs(bb.max.Z) < 0.01 and abs(bb.min.Z - M["scheda"]["z"][0]) < 0.15 and abs(bb.min.X) < 0.05 \
        and abs(bb.min.Y) < 0.05 and abs(bb.max.X - M["scheda"]["larghezza_x"]) < 0.05 \
        and abs(bb.max.Y - M["scheda"]["altezza_y"]) < 0.05
    esito(ok, f"STEP traslato: laminato x 0..{bb.max.X:.2f} y 0..{bb.max.Y:.2f} z {bb.min.Z:.2f}..{bb.max.Z:.2f}")
    fori = [f.bounding_box().center() for f in lastra.faces()
            if f.geom_type.name == "CYLINDER" and abs(f.radius - M["fori_fissaggio"][0]["diametro"] / 2) < 0.01]
    scarti = [min(math.hypot(c.X - h["x"], c.Y - h["y"]) for c in fori) for h in M["fori_fissaggio"]] if fori else [99]
    esito(len(scarti) == len(M["fori_fissaggio"]) and max(scarti) < 0.05, f"centri dei {len(scarti)} fori M3 dello STEP su meccanica.yaml, scarto max={max(scarti):.3f} mm")
    lunghi = [s_ for s_ in solidi if s_.bounding_box().min.Z < BS.taglio_reofori() - 0.05]
    basso = min(s_.bounding_box().min.Z for s_ in solidi)
    print(f"  nota {len(lunghi)} modelli con reofori oltre {M['lato_saldature']['sporgenza_reofori']} mm "
          f"(fino a z={basso:.1f}): nell'assieme sono rifilati, e vanno rifilati sulla scheda vera")
    luce = BS.MEC["scheda"]["z"][0] - BS.W_FONDO
    esito(luce >= M["lato_saldature"]["distanza_libera_consigliata"], f"luce sotto la scheda = {luce:.1f} mm")

    corpo, coperchio = s("corpo"), s("coperchio")
    # 2. margine sulle altezze stimate
    stimati = [v for v in a.voci if v.nome.startswith(("presa_", "devkit", "usb_", "modulo_lora", "F1", "J10", "morsetti", "cavo_antenna", "cavo_J1", "cavo_J2"))]
    d, chi = min((v.solido.distance_to(coperchio), v.nome) for v in stimati)
    esito(d >= B.margine_z, f"altezze stimate: distanza minima dal coperchio={d:.1f} mm ({chi}), margine {B.margine_z}")
    for dw in (-B.margine_spina_w, B.margine_spina_w):
        perc = [box(j["asse_x"] - B.plug_w / 2, j["asse_x"] + B.plug_w / 2, BS.VE0 - 25, -0.1,
                    B.cavo_w + dw - B.plug_h / 2, B.cavo_w + dw + B.plug_h / 2) for j in BS.JACK]
        libero(f"spine RJ dal fondo (piastra tolta), asse w{dw:+.0f} mm", perc[0].fuse(*perc[1:]), [corpo])
    # 3. spine USB, comandi, viti della scheda, batteria: a coperchio tolto
    interni = [v.solido for v in a.voci if v.nome.startswith(("portabatteria", "cella", "modulo_car", "modulo_ina", "fascetta"))]
    for k, u in enumerate(M["devkit"]["usb"]):
        spina = box(u["faccia_x"], u["faccia_x"] + B.usb_spina_l, u["asse_y"] - B.usb_spina_w / 2,
                    u["asse_y"] + B.usb_spina_w / 2, u["asse_z"] - B.usb_spina_h / 2, u["asse_z"] + B.usb_spina_h / 2)
        libero(f"spina USB {u['nome']} innestata da +X", spina, [corpo] + interni)
    alti = [corpo] + interni + [s("devkit_pcb"), s("devkit_antenna"), s("modulo_lora")]
    for c in M["comandi"]:
        u0, v0, u1, v1 = c["ingombro"]
        libero(f"accesso dal fronte a {c['nome']}", box(u0, u1, v0, v1, c["z"][1] + 0.1, 60), alti)
    u0, v0, u1, v1 = M["devkit"]["pcb"]["ingombro"]
    libero("accesso dal fronte alla DevKit (J5)", box(u0, u1, v0, v1, M["devkit"]["pcb"]["z"][1] + 0.1, 60), [corpo] + interni)
    for h in M["fori_fissaggio"]:
        libero(f"cacciavite sulla vite {h['nome']} della scheda", cyl(Q.viteria.m3_testa_d / 2, Q.viteria.m3_testa_h + 0.1, 60, h["x"], h["y"]),
               [corpo, s("devkit_pcb"), s("devkit_antenna"), s("modulo_lora")] + [s(f"presa_{j['nome']}") for j in BS.JACK])
    cavi = [v.solido for v in a.voci if v.gruppo == "cavo"]
    ostacoli_viti = [corpo] + interni + cavi + [s("devkit_pcb"), s("modulo_lora")]
    for m in BS.MORSETTI:
        v_vite = (m["ingombro"][1] + m["ingombro"][3]) / 2
        punte = [cyl(B.cacciavite_d / 2, m["z"][1] + 0.1, 70, m[k], v_vite) for k in ("x_vite_1", "x_vite_2")]
        libero(f"cacciavite dall'alto sulle viti di {m['nome']} ({m['funzione']})", punte[0].fuse(punte[1]), ostacoli_viti)
    arrivati = [m["nome"] for m in BS.MORSETTI if any(x.startswith(f"cavo_{m['nome']}_") for x in (v.nome for v in a.voci))]
    esito(len(arrivati) == len(BS.MORSETTI) == 7, f"cavo di potenza instradato fino a {len(arrivati)} morsetti su {len(BS.MORSETTI)}")
    curva = BS.V1 - BS.H_EFF
    esito(curva >= B.morsetti_curva, f"spazio per la curva dei cavi sopra i morsetti = {curva:.1f} mm")
    larg = corpo.bounding_box().size.X, max(corpo.bounding_box().size.Y, coperchio.bounding_box().size.Y)
    cresce = [params.VOLUME[i] - larg[i] for i in (0, 1)]
    esito(min(cresce) >= 0, f"scheda {BS.PCB_W}x{BS.PCB_H}: il contenitore entra nel piatto anche se la scheda cresce fino a "
          f"{BS.PCB_W + cresce[0]:.0f} mm in X o {BS.H_EFF + cresce[1]:.0f} mm in Y (morsetti compresi)")
    fondo = BS.VE0 - 5
    escono = [v.nome for v in a.voci if v.gruppo == "cavo" and v.solido.bounding_box().min.Y < fondo]
    esito(len(escono) == len(BS.JACK_FUORI) + 1 and f"cavo_{BS.JACK_INTERNO['nome']}" not in escono,
          f"dal fondo escono {len(escono)} cavi (5 sensori e pannello), il cavo dell'INA3221 resta dentro")
    cella = s("cella_18650")
    c = cella.bounding_box()
    estrazione = box(c.min.X, c.max.X, c.min.Y, c.max.Y, c.center().Z, 70)
    libero("batteria estratta dal fronte senza smontare la scheda", estrazione,
           [corpo] + [v.solido for v in a.voci if v.gruppo == "scheda"]
           + [v.solido for v in a.voci if v.nome.startswith(("modulo_car", "modulo_ina", "fascetta"))])

    # 4. tenuta: nessuna linea di vista verso l'interno con elevazione >= 0 (verticale = v)
    su = lambda dirs: np.array([(x, z, y) for x, y, z in dirs])
    ostacoli = [v.solido for v in a.voci if v.nome.startswith(("corpo", "coperchio", "piastra", "guarnizione", "cavo_"))]
    orig = np.array([(u, v, w) for u in (BS.U0 + 0.3, 20, 60, BS.U1 - 0.3) for v in (BS.V0 + 0.5, 0, 50, BS.V1 - 0.3)
                     for w in (-5.0, 12.0, Q.base.w_bordo - 0.3)])
    # punti dentro le borchie o i componenti non contano: si usano solo quelli nel vuoto
    q = raggi_bloccati(ostacoli, orig, su(emisfero()))
    esito(q == 1.0, f"interno e giunzione schermati da raggi con elevazione >= 0: {100 * q:.2f}%")
    d = coperchio.distance_to(s("guarnizione"))
    d2 = coperchio.distance_to(corpo)
    esito(d < 0.01 and d2 < 0.01, f"coperchio in appoggio su cordino ({d:.2f}) e bordo del corpo ({d2:.2f})")

    # 5. tetto: pioggia verticale, ombra, intercapedine
    tetto = [s("tetto"), s("pannello"), s("fermo_pannello")]
    orig = np.array([(u, BS.VE1 + BS.SK + 0.3, w) for u in np.linspace(BS.UE0, BS.UE1, 15)
                     for w in np.linspace(Q.base.gonna_w0, BS.W_FRONTE, 5)])
    q = raggi_bloccati(tetto, orig, np.array([(0.0, 1.0, 0.0)]))
    esito(q >= 0.98, f"cima del contenitore coperta dalla pioggia verticale: {100 * q:.1f}%")
    orig = np.array([(u, v, BS.W_FRONTE + 0.3) for u in np.linspace(BS.UE0, BS.UE1, 21) for v in np.linspace(BS.VE0, BS.VE1, 21)])
    quote = {el: raggi_bloccati(tetto, orig, np.array([(0.0, math.sin(math.radians(el)), math.cos(math.radians(el)))]))
             for el in (30, 45, 60)}
    esito(quote[60] >= 0.9, "frontale in ombra col sole di fronte: " + ", ".join(f"{k} gradi {100 * v:.0f}%" for k, v in quote.items()))
    freddi = [corpo, coperchio]
    d = min(x.distance_to(y) for x in [s("tetto"), s("mensola_tetto"), s("pannello"), s("fermo_pannello")] for y in freddi)
    esito(d >= B.margine_aria_tetto, f"intercapedine tetto-contenitore = {d:.1f} mm (la cella sta dentro il contenitore)")

    # 6. antenna
    ant = s("antenna_sma")
    dp, db = ant.distance_to(s("palo")), ant.distance_to(cella)
    esito(dp >= 40 and db >= 100, f"antenna verticale sul fondo: {dp:.0f} mm dalla superficie del palo, {db:.0f} mm dalla cella")
    parete = libero_fino_a(corpo, BS.SMA_UW, BS.VE0, BS.V0)
    serve = parete + B.sma_rondella_h + B.sma_dado_h
    esito(serve <= B.sma_filetto_l and abs(parete - B.sma_parete) < 0.1,
          f"SMA: parete sotto il dado={parete:.1f} mm, filetto necessario={serve:.1f} <= {B.sma_filetto_l}")

    # 7. dadi M5 delle staffe: hanno una sede, non girano, si inseriscono dalla faccia
    V = Q.viteria
    for i, v0 in enumerate(B.staffe_v):
        staffa = s(f"staffa_base_{i}")
        giri, ostr = [], 0.0
        for k in range(4):
            dado = s(f"dado_M5_staffa{i}_{k}")
            c = dado.bounding_box().center()
            ruotato = Pos(c.X, c.Y, c.Z) * Rot(0, 0, 30) * Pos(-c.X, -c.Y, -c.Z) * dado
            giri.append(vol_comune(ruotato, staffa))
            ostr = max(ostr, sum(vol_comune(Pos(0, 0, dz) * dado, staffa) for dz in (2, 4, 6)))
        esito(min(giri) > 1 and ostr <= TOL_VOL,
              f"staffa_base_{i}: 4 dadi M5 trattenuti dalla sede (ostacolo alla rotazione {min(giri):.1f} mm3), "
              f"inseribili dalla faccia (ostruzione {ostr:.1f})")

    # 8. cordino: stima della flessione del coperchio sui bordi senza viti
    f, inerzia, luce = BS.freccia_cordino()
    f0 = BS.freccia_cordino(False)[0]
    pieno = B.w_coperchio - B.nervatura_w > 1 and all(vol_comune(box(u0 + 1, u1 - 1, v0 + 0.2, v1 - 0.2, B.nervatura_w + 0.2, B.w_coperchio - 0.2), coperchio)
                >= 0.99 * (u1 - u0 - 2) * (v1 - v0 - 0.4) * (B.w_coperchio - B.nervatura_w - 0.4)
                for u0, u1, v0, v1 in BS.nervature())
    esito(pieno and f <= B.freccia_max,
          f"coperchio: freccia stimata sul cordino={f:.2f} mm (senza nervature {f0:.2f}), limite {B.freccia_max}; "
          f"luce {luce:.0f} mm, I={inerzia:.0f} mm4, carico {B.carico_cordino} N/mm (stima)")

    # 9. portafusibile: accanto al polo +, si sfila dal fronte; scolo aperto a filo del fondo
    fus = s("portafusibile_3A")
    q = fus.bounding_box()
    davanti = box(q.min.X, q.max.X, q.min.Y, q.max.Y, q.max.Z + 0.1, 70)
    libero("portafusibile sostituibile dal fronte", davanti,
           [corpo] + [v.solido for v in a.voci if v.gruppo == "scheda" or v.nome.startswith("modulo_")])
    d = q.min.Y - cella.bounding_box().max.Y
    esito(0 <= d <= 30, f"portafusibile sopra la cella, a {d:.0f} mm dal polo + ")
    u, w = BS.SCOLO_UW
    canale = cyl_y(Q.base.scolo_foro / 2 - 0.05, BS.VE0 - Q.base.scolo_collare_h - 1, BS.V0, u, w)
    libero("scolo: canale aperto dal fondo interno all'esterno", canale, [corpo])


def libero_fino_a(solido, uw, v0, v1):
    """Spessore di materiale attorno a un foro verticale, partendo da v0 (faccia esterna)."""
    u, w = uw
    r = Q.base.sma_foro / 2 + 0.6
    pezzo = box(u + r - 0.2, u + r, v0, v1, w - 0.1, w + 0.1) & solido
    return max(s.bounding_box().max.Y for s in pezzo.solids()) - v0


def main():
    sys.stdout.reconfigure(line_buffering=True, encoding="utf-8", errors="replace")
    inizio = t0 = time.time()
    # --solo nome[,nome]: solo quei gruppi, senza cancellare le altre uscite
    solo = tuple(sys.argv[sys.argv.index("--solo") + 1].split(",")) if "--solo" in sys.argv else None
    pezzi, assiemi, info = registro.costruisci_tutto(solo)
    print("Gruppi:", ", ".join(assiemi))
    for n, i in info.items():
        print(f"  {n}: {i}")
    mesh = esporta(pezzi, assiemi, pulisci=solo is None)
    print(f"  (costruzione ed esportazione: {time.time() - t0:.0f} s)")
    pool = esecutore()
    print(f"  processi per rotazioni e render: {processi()}")
    solo = tuple(sys.argv[sys.argv.index("--solo") + 1].split(",")) if "--solo" in sys.argv else None
    for passo, argomenti in ((controlla_pezzi, (pezzi, mesh)), (controlla_pareti, (pezzi, mesh)),
                             (controlla_interferenze, (assiemi,)), (controlla_viti, (assiemi,)), (controlla_sbalzi, (mesh,)),
                             (controlla_rotazione, (assiemi, pool)),
                             (controlla_bilanciamento, (assiemi,)), (controlla_acqua, (assiemi,)),
                             (controlla_montaggio, (assiemi,)),
                             (controlla_centraggio, (assiemi,)), (controlla_costole, (assiemi,)), (controlla_base, (assiemi,))):
        t0 = time.time()
        passo(*argomenti)
        print(f"  ({time.time() - t0:.0f} s)")
    if "--no-render" not in sys.argv:
        t0 = time.time()
        cartella = OUT / "render"
        cartella.mkdir(parents=True, exist_ok=True)
        compiti = [(v[0], cartella, solo) for v in viste.elenco(assiemi, pezzi) if solo is None or not v[0].startswith("pezzi_")]
        fatti = list(pool.map(render_uno, compiti))
        print(f"\n[render] {len(fatti)} PNG in {cartella}")
        print(f"  ({time.time() - t0:.0f} s)")
    pool.shutdown()
    print(f"  (tempo totale: {time.time() - inizio:.0f} s)")
    print(f"\nQuote da confermare: {len(params.da_confermare())} (cad/quote_cad.yaml e config/parametri.yaml)")
    for nome, valore, fonte in params.da_confermare():
        print(f"  {nome} = {valore}  [{fonte}]")
    print("ESITO:", "FALLITO (%d controlli)" % len(errori) if errori else "tutti i controlli superati")
    return 1 if errori else 0


if __name__ == "__main__":
    sys.exit(main())
