"""Lavori indipendenti eseguiti in più processi (rotazioni e render).

Ogni processo ricostruisce la geometria una volta sola. Il risultato delle rotazioni è identico
a quello seriale: stessi angoli, stesse coppie, e a parità di distanza vince la prima coppia
nell'ordine seriale (parte rotante, angolo, parte fissa).
"""
import math
import os
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import numpy as np
from build123d import Rot

from params import Q
from util import cyl

TONDI = ("barra", "distanziale", "rondella_EPDM", "cusc", "portamagnete", "magnete_as")


def processi():
    """CAD_JOBS oppure 2, lasciando almeno un core libero."""
    return int(os.environ.get("CAD_JOBS", 0)) or min(2, max(1, (os.cpu_count() or 2) - 1))


def bb_vicini(a, b, margine=0.0):
    x, y = a.bounding_box(), b.bounding_box()
    return all(getattr(x.min, k) - margine <= getattr(y.max, k) and getattr(y.min, k) - margine <= getattr(x.max, k)
               for k in "XYZ")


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


@lru_cache(maxsize=None)
def geometria(gruppi=None):
    import registro
    return registro.costruisci_tutto(gruppi)


@lru_cache(maxsize=None)
def _preparati(nome):
    """[(parte rotante, parti fisse che può avvicinare, è di rivoluzione)]"""
    a = geometria((nome,))[1][nome]
    margine = Q.tolleranze.gioco_mobile + 1.5
    fissi = [(f, corona(f.solido)) for f in a.gruppo("fisso")]
    out = []
    for r in a.gruppo("rotante"):
        c = corona(r.solido)
        vicini = [f for f, d in fissi if c[0] <= d[1] + margine and d[0] <= c[1] + margine
                  and c[2] <= d[3] + margine and d[2] <= c[3] + margine]
        out.append((r, vicini, c[1] - c[0] < 15 and r.nome.startswith(TONDI)))
    return out


def rotazione_angolo(compito):
    """(assieme, angolo) -> (assieme, distanza minima, chiave d'ordine, descrizione, n. distanze)."""
    nome, ang = compito
    margine = Q.tolleranze.gioco_mobile + 1.5
    migliore, calcoli = (1e9, (0, 0, 0), ""), 0
    for i, (r, vicini, tondo) in enumerate(_preparati(nome)):
        if not vicini or (tondo and ang):
            continue
        s = Rot(0, 0, ang) * r.solido
        for j, f in enumerate(vicini):
            if not bb_vicini(s, f.solido, margine):
                continue
            d = s.distance_to(f.solido)
            calcoli += 1
            if d < migliore[0]:
                migliore = (d, (i, ang, j), f"{r.nome} / {f.nome} a {ang} gradi")
    return (nome, *migliore, calcoli)


@lru_cache(maxsize=None)
def _viste(gruppi):
    import viste
    pezzi, assiemi, _ = geometria(gruppi)
    return dict((v[0], v[1:]) for v in viste.elenco(assiemi, pezzi))


def render_uno(compito):
    nome, cartella, gruppi = compito
    from render import render
    oggetti, az, el, lato = _viste(gruppi)[nome]
    render(oggetti(), cartella / f"{nome}.png", az, el, lato, nome)
    return nome


class Seriale:
    """Stessa interfaccia del pool quando CAD_JOBS=1."""

    def map(self, funzione, compiti):
        return (funzione(c) for c in compiti)

    def shutdown(self):
        pass


def esecutore():
    n = processi()
    return ProcessPoolExecutor(n) if n > 1 else Seriale()
