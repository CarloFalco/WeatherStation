# Registro decisioni

Formato: data | ID | decisione | motivo | chi l'ha presa.

| Data | ID | Decisione | Motivo | Da |
|------|----|-----------|--------|----|
| 2026-12-28 | D-001 | Hosting e release su GitHub (`CarloFalco/WeatherStation`), Gitea abbandonato | Indicazione dell'utente | utente |
| 2026-12-28 | D-002 | Archivio del vecchio progetto ESP32-S3: tag `archive/esp32-s3-v3.0.0-alpha.5` e branch `legacy/esp32-s3` su `06e7a90`, verificati con `git ls-remote` | Fase 0, passo 1-2 | orchestratore |
| 2026-12-28 | D-003 | Conservati anche `.gitattributes` (file binari) e `.gitignore` (riscritto), pur non essendo nell'elenco di 06 | Infrastruttura git, nessun codice del vecchio progetto | orchestratore |
| 2026-12-28 | D-004 | `cad/out/` non versionato: si rigenera con gli script, STL/3MF/STEP allegati alla release | Evita binari pesanti nella storia git | orchestratore |
| 2026-12-28 | D-005 | Ricevitore base senza PCB dedicato: cablaggio DevKit + modulo LoRa documentato nel manuale | La spec 04 descrive solo il PCB della stazione | orchestratore |
| 2026-12-28 | D-006 | Strumenti fuori dal PATH: si usano per percorso assoluto (vedi STATO.md, "Ambiente") | Installati dall'utente, PATH non aggiornato | orchestratore |
| 2026-12-28 | D-007 | Subagenti con modello scelto per difficoltà: haiku/sonnet per task meccanici e di raccolta, opus per schema/PCB e firmware critico | Richiesta dell'utente di ottimizzare i token | utente |
