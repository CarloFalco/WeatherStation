# Fase 0 - Archiviazione, scaffold, strumenti, budget preliminare

## Fatto
- Vecchio progetto ESP32-S3 archiviato (tag `archive/esp32-s3-v3.0.0-alpha.5`, branch `legacy/esp32-s3`).
- Scaffold: `firmware/` (ambienti station, station-release, gateway, native), `scripts/check.py`, CI GitHub Actions.
- Datasheet e disegni in `docs/riferimenti/`.
- Budget energetico `tools/energy_budget.py`.

## Prove eseguite (2026-12-28)
`python scripts/check.py`: verde (3 build, test native, budget).

| Caso | Riposo | Ciclo | Consumo | Autonomia calcolata |
|------|--------|-------|---------|---------------------|
| Nominale | 40,3 uA | 62,3 mAs | 3,50 mAh/g | 22,5 mesi |
| Peggiore (ritentativo sempre, nessun ACK, reed bloccati chiusi) | 143,5 uA | 92,1 mAs | 7,55 mAh/g | 10,4 mesi |

## Decisioni
Da D-001 a D-013 in `docs/decisioni.md`.

## Non verificato
- Nessuna corrente è misurata: 12 valori vengono da datasheet, 3 sono stime (TX SX1276, sonda terreno, pull-up I2C); anche varie durate sono stime.
- Il caso peggiore non raggiunge i 12 mesi: SYS-04 è rispettato solo nel caso nominale.
- Firmware solo scheletro: il ciclo completo è nella fase 2. La CI non è ancora stata eseguita su GitHub.
