# Fase 0 - Archiviazione, scaffold, strumenti, budget preliminare

## Fatto
- Vecchio progetto ESP32-S3 archiviato (tag `archive/esp32-s3-v3.0.0-alpha.5`, branch `legacy/esp32-s3`).
- Scaffold: `firmware/` (ambienti station, station-release, gateway, native), `scripts/check.py`, CI GitHub Actions.
- Datasheet e disegni in `docs/riferimenti/`.
- Budget energetico `tools/energy_budget.py`.

## Prove eseguite (2026-12-28)
- `python scripts/check.py`: verde in locale e nella CI GitHub (run 52305437586, commit `90ff5ec`).
- Verificatore indipendente: FAIL al primo giro (binari cancellati tra una build e l'altra; budget senza controllo dei 12 mesi), PASS dopo le correzioni.

| Caso | Riposo | Ciclo | Autonomia calcolata |
|------|--------|-------|---------------------|
| Nominale | 44,4 uA | 70,9 mAs | 20,0 mesi |
| Nominale + autoscarica cella 2%/mese | 44,4 uA | 70,9 mAs | 13,3 mesi |
| Nominale + cella e protezione 5%/mese (valore generico) | 44,4 uA | 70,9 mAs | 8,9 mesi |
| Peggiore (ritentativo sempre, nessun ACK, RAIN bloccato chiuso) | 125,0 uA | 109,9 mAs | 10,1 mesi |

## Decisioni
Da D-001 a D-015 in `docs/decisioni.md`.

## Non verificato
- Nessuna corrente è misurata: i valori vengono da datasheet o sono stime marcate in `tools/energy_budget.yaml`.
- SYS-04 è rispettato nel caso nominale; non lo è nel caso peggiore e con autoscarica del 5%/mese. Serve il datasheet della cella reale.
