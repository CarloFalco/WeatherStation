"""Rasterizzatore ortografico con z-buffer (solo numpy + pillow), per i PNG di controllo."""
import math

import numpy as np
from PIL import Image, ImageDraw


def mesh(solido, tol=0.08):
    v, t = solido.tessellate(tol, 0.2)
    return np.array([(p.X, p.Y, p.Z) for p in v], float), np.array(t, int)


def render(oggetti, percorso, az=-60, el=25, lato=1500, titolo=""):
    """oggetti: lista di (solido, colore). az/el in gradi: direzione verso la camera."""
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    destra = np.array([-math.sin(a), math.cos(a), 0.0])
    su = np.cross(d, destra)
    M = np.array([destra, su, d])
    luce = d + 0.55 * su - 0.35 * destra
    luce /= np.linalg.norm(luce)
    dati = []
    for solido, colore in oggetti:
        v, t = mesh(solido)
        if len(t):
            dati.append((v, t, colore))
    tutti = np.vstack([v @ M.T for v, _, _ in dati])
    mn, mx = tutti.min(0), tutti.max(0)
    ss = 2
    W = lato * ss
    scala = 0.94 * W / max(mx[0] - mn[0], mx[1] - mn[1])
    w = int((mx[0] - mn[0]) * scala + 0.06 * W) + 2
    h = int((mx[1] - mn[1]) * scala + 0.06 * W) + 2
    zbuf = np.full((h, w), -1e18)
    img = np.full((h, w, 3), 255.0)
    ids = np.zeros((h, w), int)
    nrm = np.zeros((h, w, 3))
    for k, (v, t, colore) in enumerate(dati, 1):
        p = v @ M.T
        px = (p[:, 0] - mn[0]) * scala + 0.03 * W
        py = h - ((p[:, 1] - mn[1]) * scala + 0.03 * W)
        for tri in t:
            x, y, z = px[tri], py[tri], p[tri, 2]
            n = np.cross(v[tri[1]] - v[tri[0]], v[tri[2]] - v[tri[0]])
            nl = np.linalg.norm(n)
            if nl < 1e-12:
                continue
            n /= nl
            det = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
            if abs(det) < 1e-9:
                continue
            x0, x1 = max(int(x.min()), 0), min(int(x.max()) + 2, w)
            y0, y1 = max(int(y.min()), 0), min(int(y.max()) + 2, h)
            gx, gy = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
            l0 = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / det
            l1 = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / det
            l2 = 1 - l0 - l1
            dentro = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6)
            if not dentro.any():
                continue
            zz = l0 * z[0] + l1 * z[1] + l2 * z[2]
            sub = zbuf[y0:y1, x0:x1]
            vis = dentro & (zz > sub)
            if not vis.any():
                continue
            sub[vis] = zz[vis]
            s = 0.35 + 0.65 * abs(float(n @ luce))
            img[y0:y1, x0:x1][vis] = np.array(colore) * s
            ids[y0:y1, x0:x1][vis] = k
            nrm[y0:y1, x0:x1][vis] = n if n @ d >= 0 else -n
    bordo = np.zeros((h, w), bool)
    for asse in (0, 1):
        dz = np.abs(np.diff(zbuf, axis=asse)) > 1.2
        di = np.diff(ids, axis=asse) != 0
        dn = np.linalg.norm(np.diff(nrm, axis=asse), axis=2) > 0.6
        b = dz | di | dn
        if asse == 0:
            bordo[:-1] |= b
        else:
            bordo[:, :-1] |= b
    img[bordo] *= 0.3
    out = Image.fromarray(img.clip(0, 255).astype(np.uint8)).resize((w // ss, h // ss), Image.LANCZOS)
    if titolo:
        ImageDraw.Draw(out).text((8, 6), titolo, fill=(0, 0, 0))
    out.save(percorso)
