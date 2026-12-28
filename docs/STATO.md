# Stato del progetto

Ultimo aggiornamento: 2026-12-28 — fase 0 in corso.

## Fase corrente
Fase 0: archiviazione, scaffold, verifica strumenti, riferimenti e datasheet, budget energetico preliminare (tag `v4.0.0-alpha.1`).

| Passo | Stato |
|-------|-------|
| Archiviazione (tag + branch legacy, push verificato) | fatto |
| Rimozione vecchi file, PDF in `docs/riferimenti/` | fatto (branch `feat/repo-fase0`) |
| Verifica strumenti | fatto |
| Scaffold repository | da fare |
| Riferimenti e datasheet in `docs/riferimenti/` | da fare |
| Budget energetico preliminare (`tools/energy_budget.py`) | da fare |
| Verificatore | da fare |
| Tag e release `v4.0.0-alpha.1` | da fare (richiede `gh auth login` dell'utente) |

## Ambiente (Windows, strumenti fuori dal PATH)
| Strumento | Percorso |
|-----------|----------|
| Python + venv | `.venv\Scripts\python.exe` (build123d 0.15.0, trimesh, pyyaml) |
| PlatformIO 6.2.0 | `.venv\Scripts\pio.exe` |
| g++ 16.2 (MSYS2 UCRT) | `C:\msys64\ucrt64\bin` (da aggiungere al PATH per `pio test -e native`) |
| kicad-cli 10.0 | `C:\Users\cecyb\AppData\Local\Programs\KiCad\10.0\bin\kicad-cli.exe` |
| Java | Temurin 25 nel PATH |
| Freerouting | `C:\tools\freerouting.jar` |
| gh 2.108 | `C:\Program Files\GitHub CLI\gh.exe` (non nel PATH della sessione), NON autenticato |

## Parametri `da_confermare` in uso con valore di default
gateway.board, batteria, pannello, caricatore, lora, pluviometro.mm_per_impulso, anemometro.mps_per_hz, moduli_mm.*, palo, stampante.

## Aperti / rischi
- `gh auth login` da eseguire dall'utente prima della prima release.
- Progetto dentro OneDrive: possibili blocchi di file durante build (consigliato spostarlo).
- Filtro ANEMO 100 nF con pull-up 100k taglia sopra ~30 m/s: proposta 10 nF (in attesa di risposta utente).
- Energia per ciclo al limite (3V3_SW acceso durante i 3 s di vento): da confermare col budget.
- Reed fermo chiuso: RAIN 70 uA, ANEMO 33 uA continui (caso peggiore).
- Footprint connettori RJ: modello ignoto, `da_confermare`.
