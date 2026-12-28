# Stato del progetto

Ultimo aggiornamento: 2026-12-28 — fase 0 in chiusura, fasi 1 e 4 (sensori) avviate in parallelo su richiesta dell'utente.

## Fase corrente
Fase 0: archiviazione, scaffold, verifica strumenti, riferimenti e datasheet, budget energetico preliminare (tag `v4.0.0-alpha.1`).

| Passo | Stato |
|-------|-------|
| Archiviazione (tag + branch legacy, push verificato) | fatto |
| Rimozione vecchi file, PDF in `docs/riferimenti/` | fatto (branch `feat/repo-fase0`) |
| Verifica strumenti | fatto |
| Scaffold repository | fatto, `scripts/check.py` verde |
| Riferimenti e datasheet in `docs/riferimenti/` | fatto (commit `8972a56`) |
| Budget energetico preliminare (`tools/energy_budget.py`) | fatto: nominale 22,5 mesi, caso peggiore 10,4 mesi |
| Verificatore | in corso |
| Tag e release `v4.0.0-alpha.1` | da fare |

## Lavori in parallelo (se la sessione si interrompe: controllare i file non committati e riprendere)
| Lavoro | Agente | Cartella | Stato |
|--------|--------|----------|-------|
| Fase 1: schema elettrico | pcb-engineer | `hardware/` | in corso |
| Fase 4a: CAD sensori (C, D, E, F, braccio) | cad-engineer | `cad/` | in corso |
| Fase 2: firmware stazione e base | firmware-engineer | `firmware/`, `tools/`, `scripts/` | in corso |
| Fase 3: PCB, poi fase 4b: CAD base | pcb-engineer, cad-engineer | | dopo la fase 1 / dopo `meccanica.yaml` |

## Ambiente (Windows, strumenti fuori dal PATH)
| Strumento | Percorso |
|-----------|----------|
| Python + venv | `.venv\Scripts\python.exe` (build123d 0.15.0, trimesh, pyyaml) |
| PlatformIO 6.2.0 | `.venv\Scripts\pio.exe` |
| g++ 16.2 (MSYS2 UCRT) | `C:\msys64\ucrt64\bin` (da aggiungere al PATH per `pio test -e native`) |
| kicad-cli 10.0 | `C:\Users\cecyb\AppData\Local\Programs\KiCad\10.0\bin\kicad-cli.exe` |
| Java | Temurin 25 nel PATH |
| Freerouting | `C:\tools\freerouting.jar` |
| gh 2.108 | `C:\Program Files\GitHub CLI\gh.exe` (non nel PATH della sessione), autenticato |

## Parametri `da_confermare` in uso con valore di default
gateway.board, batteria, pannello, caricatore, lora, pluviometro.mm_per_impulso, anemometro.mps_per_hz, moduli_mm.*, palo, stampante.

## Aperti / rischi
- Progetto dentro OneDrive: possibili blocchi di file durante build (consigliato spostarlo).
- Filtro ANEMO 100 nF con pull-up 100k taglia sopra ~30 m/s: si procede con 10 nF (D-012), stesso footprint: l'utente può ancora cambiarlo.
- Budget: caso nominale nei limiti (62,3 mAs/ciclo), caso peggiore 10,4 mesi (< 12). Valori calcolati, non misurati.
- Reed fermo chiuso: RAIN 70 uA, ANEMO 33 uA continui (caso peggiore).
- Footprint connettori RJ: modello ignoto, `da_confermare`.
