"""Elenco dei render: assiemi, sezioni, dettagli, pezzi sul piatto."""
from build123d import Pos, Rot

from render import render
from util import box

G = 500


def taglia(solido, semispazio):
    r = solido - semispazio
    return r


def sezione(voci, piano):
    """Rimuove il semispazio davanti al piano: 'y' toglie y<0, 'x' toglie x>0."""
    blocco = box(-G, G, -G, 0, -G, G) if piano == "y" else box(0, G, -G, G, -G, G)
    out = []
    for v in voci:
        s = taglia(v.solido, blocco)
        if s is not None and s.solids():
            out.append((s, v.colore))
    return out


def _og(voci, escludi=()):
    return [(v.solido, v.colore) for v in voci if not v.nome.startswith(tuple(escludi) or ("\0",))]


def _solo(voci, nomi):
    return [(v.solido, v.colore) for v in voci if v.nome.startswith(tuple(nomi))]


def tutte(assiemi, pezzi, cartella):
    cartella.mkdir(parents=True, exist_ok=True)
    fatti = []

    def r(nome, oggetti, az, el, lato=1500):
        render(oggetti, cartella / f"{nome}.png", az, el, lato, nome)
        fatti.append(nome)

    for nome, a in assiemi.items():
        v = a.voci
        r(f"{nome}_assieme", _og(v), -65, 22)
    for nome in ("direzione_vento", "anemometro"):
        if nome not in assiemi:
            continue
        v = assiemi[nome].voci
        testa = [x for x in v if x.nome not in ("palo", "braccio", "cavallotto")
                 and not x.nome.startswith(("vite_M5", "vite_M4"))]
        r(f"{nome}_testa", _og(testa), -55, 28, 1100)
        r(f"{nome}_sezione_y", sezione(testa, "y"), -90, 0)
        r(f"{nome}_sezione_x", sezione(testa, "x"), 0, 0)
        r(f"{nome}_pianta", _og(v), -90, 89)
    if "direzione_vento" in assiemi:
        v = assiemi["direzione_vento"].voci
        r("det_coperchio_as5600", _solo(v, ["coperchio_as5600", "modulo_as", "chip_as", "vite_M2.5", "rondella_M2.5"]), -60, 50, 900)
        r("det_corpo_sotto", _solo(v, ["corpo", "inserto"]), -90, -80, 900)
        r("det_mozzo_banderuola_sotto", _solo(v, ["mozzo_banderuola"]), -60, -55, 900)
    if "anemometro" in assiemi:
        v = assiemi["anemometro"].voci
        r("det_reed_da_sotto", _solo(v, ["corpo", "reed", "cusc_basso"]), -90, -80, 900)
        r("det_fermareed_da_sotto", _solo(v, ["corpo", "fermareed", "vite_M2.5"]), -90, -70, 900)
        r("det_mozzo_rotore_sotto", _solo(v, ["mozzo_rotore", "magnete"]), -80, -60, 900)
    if "schermo_bme280" in assiemi:
        v = assiemi["schermo_bme280"].voci
        senza_palo = [x for x in v if x.nome != "palo"]
        r("schermo_sezione", sezione(senza_palo, "y"), -90, 0)
        r("schermo_sezione_x", sezione(senza_palo, "x"), 0, 0, 1100)
        r("schermo_base_modulo", _solo(v, ["base_schermo", "modulo"]), -60, 30, 900)
        r("schermo_sotto", _og(senza_palo), -60, -50, 1100)
    if "sonda_terreno" in assiemi:
        v = assiemi["sonda_terreno"].voci
        r("sonda_sezione_x", sezione(v, "x"), 0, 0, 1100)
        r("sonda_sezione_y", sezione(v, "y"), -90, 0, 1100)
        r("sonda_cappuccio", _solo(v, ["cappuccio"]), -65, 20, 900)

    # pezzi nell'orientamento di stampa, affiancati
    nomi = sorted(pezzi)
    for pagina in range(0, len(nomi), 7):
        oggetti, x = [], 0.0
        for n in nomi[pagina:pagina + 7]:
            s = orienta(pezzi[n])
            bb = s.bounding_box()
            oggetti.append((Pos(x - bb.min.X, -bb.center().Y, 0) * s, (200, 190, 150)))
            x += bb.size.X + 12
        r(f"pezzi_stampa_{pagina // 7 + 1}", oggetti, -90, 40, 1600)
    return fatti


def orienta(pezzo):
    """Ruota nell'orientamento di stampa e appoggia su z=0."""
    s = Rot(*pezzo.stampa) * pezzo.solido
    return Pos(0, 0, -s.bounding_box().min.Z) * s
