"""Elenco dei gruppi da produrre. Per la base stazione: aggiungere qui ("base", modulo)."""
import anemometro
import base
import braccio
import schermo
import sonda
import vento_direzione
from params import produci
from util import Assieme

GRUPPI = [("direzione_vento", vento_direzione), ("anemometro", anemometro),
          ("schermo_bme280", schermo), ("sonda_terreno", sonda), ("base", base)]


def costruisci_tutto(gruppi=None):
    """gruppi: nomi da costruire (None = tutti quelli con produci: true)."""
    pezzi, assiemi, info = {}, {}, {}
    for nome, modulo in GRUPPI:
        if not produci(nome) or (gruppi and nome not in gruppi):
            continue
        pz, ass, inf = modulo.costruisci()
        for p in pz:
            pezzi.setdefault(p.nome, p)
        assiemi[nome], info[nome] = ass, inf
    if {"direzione_vento", "anemometro"} & set(assiemi):
        for p in braccio.pezzi():
            if p.nome == "cavallotto_palo" and p.nome in pezzi:
                p.qta += pezzi[p.nome].qta
            pezzi[p.nome] = p
        for nome in ("direzione_vento", "anemometro"):
            if nome in assiemi:
                zmin, zmax = -120, 170
                voci = assiemi[nome].voci + braccio.voci_braccio() + [braccio.voce_palo(zmin, zmax)]
                assiemi[nome] = Assieme(nome, voci, rotazione_completa=True)
    return pezzi, assiemi, info
