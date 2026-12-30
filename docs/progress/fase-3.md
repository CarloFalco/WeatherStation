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

# Revisione 3.0 (2026-12-30)

Sostituisce la scheda descritta sopra.

## Fatto
- Caricatore CN3791, protezione della cella e dall'inversione, blocco della carica sotto 0 °C e sopra 60 °C, RFM95W saldato, BAV99, tutto su 100x121 mm. Saldatura a mano, componenti su un solo lato.
- Batteria solo su J10 (JST XH); morsetto a 4 vie per l'INA3221 non modificato.

## Prove
- ERC e DRC 0; 184 simulazioni con modelli semplificati.
- Verificatore indipendente. Schema: FAIL su `46ac6da` (carica bloccata con cella scarica, dipendenza dal filo POW), PASS su `e40a06c`. PCB: PASS su `5d804d0`, 111 reti ricostruite dal rame dei gerber.

## Decisioni
D-044, D-045, D-047...D-052.

## Non verificato
Nulla è stato provato su hardware: caricatore, protezioni, radio, temperature, saldatura. Impronte dei pezzi dell'utente (stampa 1:1).
