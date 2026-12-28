"""Elenco dei render: assiemi, sezioni, dettagli, pezzi sul piatto."""
from build123d import Pos, Rot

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


def elenco(assiemi, pezzi):
    """[(nome, funzione che produce gli oggetti, az, el, lato)]: la geometria si calcola solo se richiesta."""
    fatti = []

    def r(nome, oggetti, az, el, lato=1500):
        fatti.append((nome, oggetti, az, el, lato))

    for nome, a in assiemi.items():
        v = a.voci
        r(f"{nome}_assieme", lambda v=v: _og(v), -65, 22)
    for nome in ("direzione_vento", "anemometro"):
        if nome not in assiemi:
            continue
        v = assiemi[nome].voci
        testa = [x for x in v if x.nome not in ("palo", "braccio", "cavallotto")
                 and not x.nome.startswith(("vite_M5", "vite_M4"))]
        r(f"{nome}_testa", lambda testa=testa: _og(testa), -55, 28, 1100)
        r(f"{nome}_sezione_y", lambda testa=testa: sezione(testa, "y"), -90, 0)
        r(f"{nome}_sezione_x", lambda testa=testa: sezione(testa, "x"), 0, 0)
        r(f"{nome}_pianta", lambda v=v: _og(v), -90, 89)
    if "direzione_vento" in assiemi:
        v = assiemi["direzione_vento"].voci
        r("det_coperchio_as5600", lambda v=v: _solo(v, ["coperchio_as5600", "modulo_as", "chip_as", "vite_M2.5", "telaio"]), -60, 50, 900)
        r("det_centraggio", lambda v=v: sezione([x for x in v if x.nome.startswith(
            ("corpo", "collare", "cusc", "coperchio", "modulo", "chip", "telaio", "vite_M2.5"))]
            + [_dima()], "y"), -90, 0, 1100)
        r("det_corpo_sotto", lambda v=v: _solo(v, ["corpo", "inserto"]), -90, -80, 900)
        r("det_mozzo_banderuola_sotto", lambda v=v: _solo(v, ["mozzo_banderuola"]), -60, -55, 900)
    if "anemometro" in assiemi:
        v = assiemi["anemometro"].voci
        r("det_reed_da_sotto", lambda v=v: _solo(v, ["corpo", "reed", "cusc_basso"]), -90, -80, 900)
        r("det_fermareed_da_sotto", lambda v=v: _solo(v, ["corpo", "fermareed", "vite_M2.5"]), -90, -70, 900)
        r("det_mozzo_rotore_sotto", lambda v=v: _solo(v, ["mozzo_rotore", "magnete"]), -80, -60, 900)
    if "schermo_bme280" in assiemi:
        v = assiemi["schermo_bme280"].voci
        senza_palo = [x for x in v if x.nome != "palo"]
        r("schermo_sezione", lambda senza_palo=senza_palo: sezione(senza_palo, "y"), -90, 0)
        r("schermo_sezione_x", lambda senza_palo=senza_palo: sezione(senza_palo, "x"), 0, 0, 1100)
        r("schermo_base_modulo", lambda v=v: _solo(v, ["base_schermo", "modulo"]), -60, 30, 900)
        r("schermo_sotto", lambda senza_palo=senza_palo: _og(senza_palo), -60, -50, 1100)
    if "sonda_terreno" in assiemi:
        v = assiemi["sonda_terreno"].voci
        r("sonda_sezione_x", lambda v=v: sezione(v, "x"), 0, 0, 1100)
        r("sonda_sezione_y", lambda v=v: sezione(v, "y"), -90, 0, 1100)
        r("sonda_cappuccio", lambda v=v: _solo(v, ["cappuccio"]), -65, 20, 900)

    # pezzi nell'orientamento di stampa, affiancati
    nomi = sorted(pezzi)
    for pagina in range(0, len(nomi), 7):
        r(f"pezzi_stampa_{pagina // 7 + 1}", lambda gruppo=nomi[pagina:pagina + 7]: _affiancati(pezzi, gruppo),
          -90, 40, 1600)
    return fatti


def _dima():
    import corpo as K
    from util import Voce
    return Voce("dima", K.dima_centraggio(), (60, 110, 180), 1.0)


def _affiancati(pezzi, nomi):
    oggetti, x = [], 0.0
    for n in nomi:
        s = orienta(pezzi[n])
        bb = s.bounding_box()
        oggetti.append((Pos(x - bb.min.X, -bb.center().Y, 0) * s, (200, 190, 150)))
        x += bb.size.X + 12
    return oggetti


def orienta(pezzo):
    """Ruota nell'orientamento di stampa e appoggia su z=0."""
    s = Rot(*pezzo.stampa) * pezzo.solido
    return Pos(0, 0, -s.bounding_box().min.Z) * s
