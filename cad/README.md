# cad/

Parti stampabili (build123d). Vedi `docs/spec/05-cad.md`. Istruzioni di stampa e distinta: `STAMPA.md`.

```
.venv\Scripts\python.exe -m pip install -r cad\requirements.txt
.venv\Scripts\python.exe cad\check.py              # controlli + STEP/STL/3MF + render (circa 25 minuti con 2 processi; `CAD_JOBS=n` fissa i processi, default 2)
.venv\Scripts\python.exe cad\check.py --no-render
.venv\Scripts\python.exe cad\check.py --solo base   # un solo gruppo
```

Exit code diverso da 0 se un controllo fallisce. Uscite in `cad/out/` (non versionate): `step/`, `stl/`, `3mf/`, `render/`.

| File | Contenuto |
|------|-----------|
| `quote_cad.yaml` | quote non presenti in `config/parametri.yaml`: valore, fonte, da_confermare |
| `src/params.py`, `util.py`, `minuteria.py` | lettura parametri, primitive, componenti comprati |
| `src/corpo.py` | corpo sensore comune, coperchi, albero, mozzo a labirinto |
| `src/vento_direzione.py`, `anemometro.py`, `schermo.py`, `sonda.py`, `braccio.py` | parti C, D, E, F e braccio a palo |
| `src/base.py` | parte A: contenitore, passacavi, tetto, mensola, attacco a palo (usa `hardware/meccanica.yaml` e lo STEP) |
| `src/registro.py` | elenco dei gruppi |
| `src/render.py`, `viste.py` | render PNG |
| `src/paralleli.py` | rotazioni e render in più processi |
| `check.py` | solidi, mesh, volume di stampa, pareti, interferenze, rotazione, bilanciamento, schermatura, montaggio |

Il modello è solo geometrico: resistenza, tenuta reale all'acqua, comportamento aerodinamico e campo del reed non sono simulati.
