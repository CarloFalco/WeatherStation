# Fase 1 - Schema elettrico e pinout

## Fatto
- Schema KiCad generato da script (`hardware/scripts/`), librerie locali, BOM, PDF.
- Pinout della spec 01 controllato su datasheet ESP32-C6 e schemi Espressif v1.2 e v1.4.

## Prove
- ERC 0 errori e 0 warning; `verifica_netlist.py` 434 controlli, 0 errori.
- Verificatore indipendente: PASS (28/12), riverificato con i morsetti a vite nel commit `cc7fc45` (PASS, 29/12).

## Decisioni
D-008, D-009, D-012, D-016..D-023, D-036, D-038.

## Non verificato
Nulla è stato provato su hardware: tenuta ESD, consumi, cadute di tensione, piedinatura dei pezzi acquistati.
