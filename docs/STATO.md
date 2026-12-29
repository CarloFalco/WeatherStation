# Stato del progetto

Ultimo aggiornamento: 2026-12-29 — fase 0 chiusa (`v4.0.0-alpha.1`); fasi 1 e 3 PASS; fasi 2 e 4 in chiusura; fase 5 iniziata.

## Fase 0 (chiusa)
Archiviazione, scaffold, verifica strumenti, riferimenti e datasheet, budget energetico preliminare (tag `v4.0.0-alpha.1`). Per le fasi successive vedi "Lavori in parallelo".

| Passo | Stato |
|-------|-------|
| Archiviazione (tag + branch legacy, push verificato) | fatto |
| Rimozione vecchi file, PDF in `docs/riferimenti/` | fatto (branch `feat/repo-fase0`) |
| Verifica strumenti | fatto |
| Scaffold repository | fatto, `scripts/check.py` verde |
| Riferimenti e datasheet in `docs/riferimenti/` | fatto (commit `8972a56`) |
| Budget energetico preliminare (`tools/energy_budget.py`) | fatto: nominale 20,0 mesi, caso peggiore 10,1 |
| Verificatore | PASS al secondo giro, CI verde |
| Tag e release `v4.0.0-alpha.1` | fatto |

## Lavori in parallelo (se la sessione si interrompe: controllare i file non committati e riprendere)
| Lavoro | Agente | Cartella | Stato |
|--------|--------|----------|-------|
| Fase 1: schema elettrico | pcb-engineer | `hardware/` | verifica su `46ac6da` FAIL, correzioni piccole in corso: G1 Q9 può bloccare la carica con cella scarica, G2 filo POW mancante = nessuna carica, più M1-M5, J24 da togliere (D-047) e blocco gelo da aggiungere (D-048), RFM95W saldato sul PCB (D-049). Poi nuova verifica, poi PCB |
| Fase 3: PCB | pcb-engineer | `hardware/` | da rifare dopo il PASS dello schema. `.kicad_pcb`, gerber, STEP e `meccanica.yaml` sono della VECCHIA scheda: NON ordinare |
| Fase 4a: CAD sensori (C, D, E, F, braccio) | cad-engineer | `cad/` | SOSPESA dall'utente (D-046); nessun rilievo aperto sui pezzi, manca il foro di estrazione nel provino (N7) |
| Fase 2: firmware stazione e base | firmware-engineer | `firmware/`, `tools/`, `scripts/` | adattata a D-045, `check.py` verde (135 test native); manca la verifica indipendente. Da allineare allo schema definitivo: `VPAN_DIVIDER` in `pins.h` (11,0 provvisorio) e voci di riposo del budget (CN3791, protezione cella, BAV99) |
| Fase 4b: CAD base | cad-engineer | `cad/` | SOSPESA dall'utente (D-046). In `cad/` ci sono modifiche N1-N8 incomplete e NON committate: non cancellarle. Il check nuovo sul ristagno (N2) non rileva il difetto iniettato. Contenitore da rifare sulla nuova scheda. NON stampare la base |
| Fase 5: manuale e collaudo | orchestratore | `docs/` | fase 9 del manuale e prove M-01, M-02 scritte; manca la revisione finale |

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
- Autonomia: con autoscarica ipotizzata 2,5%/mese il nominale scende a circa 13 mesi, e con reed anemometro fermo chiuso può andare sotto 12. L'utente ha scelto di lasciare 3V3_SW acceso durante il vento (D-022): il margine va confermato con la misura dei consumi.
- Progetto dentro OneDrive: possibili blocchi di file durante build (consigliato spostarlo).
- Filtro ANEMO 100 nF con pull-up 100k taglia sopra ~30 m/s: si procede con 10 nF (D-012), stesso footprint: l'utente può ancora cambiarlo.
- Budget calcolato, non misurato: nominale 20,9 mesi; 13,7 con autoscarica 2%/mese; 9,1 con 5%/mese (cella + protezione, valore generico); peggiore 10,1. Serve il datasheet della cella reale.
- Senza `uploadfs` (config.ini sulla scheda) la stazione non trasmette: va scritto nel manuale di messa in servizio.
- UART0 TX resta alto da reset a `setup()` (circa 150 ms) anche in `station-release`: non eliminabile dal firmware.
- Reed fermo chiuso: ANEMO risolto a progetto con D-020 (da applicare in firmware, schema e BOM, poi verificare); RAIN circa 70 uA continui, solo in caso di guasto o basculante bloccato.
- Footprint connettori RJ: modello ignoto, `da_confermare`.
