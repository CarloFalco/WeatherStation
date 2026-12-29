# Fase 2 - Firmware stazione e ricevitore

## Fatto
- Ciclo completo della stazione, gestione dei guasti per singola fase, protocollo v2 con `rc` e `rk`, ricevitore MQTT con discovery Home Assistant.
- Simulatore di I2C, radio, orologio e watchdog per provare i guasti senza scheda.

## Prove
- `scripts/check.py` verde: 3 build, immagine LittleFS, 131 test native, 8 test del budget, controllo SYS-05 su sorgenti ed ELF.
- Verificatore indipendente: tre FAIL (attese infinite, pioggia falsata, radio accesa dopo guasti ripetuti, configurazione non riletta, tasto reset inefficace), poi PASS su `9ad882b` (29/12).
- Dopo il PASS: solo lettura di `config.ini` con BOM UTF-8 e commenti lunghi, con test dedicato.

## Decisioni
D-014, D-015, D-020, D-022, D-024..D-029, D-032, D-033, D-037, D-041.

## Non verificato
- Nulla è stato provato su hardware: consumi, light sleep, risvegli, radio, portata, Home Assistant reale. Prove in `docs/collaudo.md`.
- Autonomia calcolata: 20,9 mesi nominali, 13,7 con autoscarica 2%/mese, 9,1 con 5%/mese, 10,1 nel caso peggiore (requisito: 12).
