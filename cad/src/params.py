"""Lettura di config/parametri.yaml e cad/quote_cad.yaml."""
from pathlib import Path
from types import SimpleNamespace

import yaml

CAD = Path(__file__).resolve().parents[1]
ROOT = CAD.parent


def _load(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


P = _load(ROOT / "config" / "parametri.yaml")
_RAW = _load(CAD / "quote_cad.yaml")

# Q.gruppo.chiave -> valore
Q = SimpleNamespace(**{g: SimpleNamespace(**{k: v[0] for k, v in d.items()}) for g, d in _RAW.items()})


def da_confermare():
    """Elenco (nome, valore, fonte) delle quote ipotizzate."""
    out = [(f"{g}.{k}", v[0], v[1]) for g, d in _RAW.items() for k, v in d.items() if v[2]]
    for k, v in P.items():
        if isinstance(v, dict) and v.get("da_confermare"):
            out.append((f"parametri.{k}", {a: b for a, b in v.items() if a != "da_confermare"}, "parametri.yaml"))
    for k, v in P["moduli_mm"].items():
        if v.get("da_confermare"):
            out.append((f"parametri.moduli_mm.{k}", [v["l"], v["p"], v["h"]], "parametri.yaml"))
    return out


def reed_dim():
    """(diametro, lunghezza) da minuteria.reed, es. 'GPS14A 2.7x14'."""
    d, l = P["minuteria"]["reed"].split()[-1].split("x")
    return float(d), float(l)


def produci(nome):
    return bool(P["cad"][nome]["produci"])


PALO_D = float(P["palo"]["diametro_mm"])
VOLUME = [float(v) for v in P["stampante"]["volume_mm"]]
UGELLO = float(P["stampante"]["ugello_mm"])
