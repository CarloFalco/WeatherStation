# Fase 3 - PCB

## Fatto
- Scheda 100x121 mm, 2 strati, solo THT, con morsetti a vite per la potenza (D-036). Gerber, BOM, PDF 1:1, STEP, `meccanica.yaml`.
- `docs/PRIMA-DI-ORDINARE.md` e `docs/cablaggio-alimentazione.md`.

## Prove
- DRC con parità dello schema: 0 violazioni, 0 reti aperte.
- Verificatore indipendente: FAIL su `349aac3` (sagoma XH di J17 capovolta), PASS su `cc7fc45`: 67 reti ricostruite dal rame dei gerber, nessuna spezzata e nessun corto.

## Decisioni
D-019, D-021, D-023, D-035, D-036, D-038, D-039.

## Non verificato
Montaggio e saldatura reali; impronte dei pezzi in possesso dell'utente (checklist prima dell'ordine); capacità e prezzo JLCPCB oltre 100x100 mm.
