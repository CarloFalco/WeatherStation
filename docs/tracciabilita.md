# Tracciabilità dei requisiti

Stati: `aperto`, `progettato`, `verificato-software`, `validato-hardware` (solo l'utente).

| ID | Requisito (sintesi) | Ver. | Realizzato in | Prova eseguita | Stato |
|----|---------------------|------|---------------|----------------|-------|
| SYS-01 | Stazione a batteria ESP32-C6-DevKitC-1 + SX1276 868 MHz | U | `hardware/`, `firmware/station/` | ERC, DRC, test con hardware simulato; collaudo V, R-01, R-06, M-05 | progettato |
| SYS-02 | Base LoRa→MQTT con discovery Home Assistant | T,U | `firmware/gateway/`, `lib/logic/ha_discovery` | test native; collaudo R-01..R-05 | verificato-software |
| SYS-03 | Più stazioni distinte da `id` | T | `lib/logic/gateway_state` | test native con più `id` | verificato-software |
| SYS-04 | Autonomia >= 12 mesi a sola batteria, invio ogni 10 min | A,U | `tools/energy_budget.py` | budget calcolato: 21,3 mesi nominale (senza autoscarica), 13,9 con autoscarica 2%/mese, 9,1 con 5%/mese, 8,5 caso peggiore | progettato |
| SYS-05 | Nessun OTA, niente WiFi/BLE/Zigbee sulla stazione | T | `firmware/station/`, `tools/check_no_radio.py` | controllo su sorgenti ed ELF in CI | verificato-software |
| SYS-06 | Montaggio su palo (diametro da parametri) | U | | | aperto |
| SEN-01 | BME280 T/RH/P |  | `lib/drivers/bme280.cpp`, J11 | compensazione confrontata col datasheet; collaudo N-02 | verificato-software |
| SEN-02 | AS5600 direzione vento |  | `lib/drivers/sensors.cpp`, J13 | test con I2C simulato; collaudo N-03 | verificato-software |
| SEN-03 | Anemometro reed |  | `lib/drivers/pulse_input.cpp`, J16 | test native; collaudo N-04 | verificato-software |
| SEN-04 | Pluviometro reed, sveglia da deep sleep |  | `lib/drivers/pulse_input.cpp`, `lib/logic/rain*`, J15 | test native e simulati; collaudo N-05, N-06 | verificato-software |
| SEN-05 | Sonda capacitiva terreno |  | `lib/logic/soil`, J14 | test native; collaudo N-07 | verificato-software |
| SEN-06 | INA3221 batteria/carico/carica + tensione pannello |  | `lib/logic/battery`, `lib/drivers/sensors.cpp`, J12, J20, partitore su GPIO4 | test con I2C e ADC simulati; collaudo N-08, P-01, P-02 | verificato-software |
| PRD-01 | PCB KiCad da zero | T | `hardware/weatherstation.kicad_*` | ERC, DRC, 111 reti ricostruite dai gerber, verifica indipendente | verificato-software |
| PRD-02 | Saldatura a mano: THT e SMD con piedini accessibili | A | `hardware/fab/weatherstation_bom.csv` | contenitori e distanze fra piazzole controllati su schema e PCB | verificato-software |
| PRD-06 | Caricatore solare integrato, pannello e batteria diretti sulla scheda | A,U | `hardware/weatherstation.kicad_sch` | ERC, netlist, simulazioni con modelli semplificati, verifica indipendente; collaudo S-03, S-04 | progettato |
| PRD-03 | JLCPCB circuito nudo, ordine dell'utente | U | `hardware/fab/`, `docs/PRIMA-DI-ORDINARE.md` | collaudo M-04 | progettato |
| PRD-04 | Parti in ASA/PETG | A,U | | | aperto |
| PRD-05 | Git + release SemVer su GitHub | T | repository GitHub, `.github/workflows/ci.yml` | release `v4.0.0-alpha.1` e `v4.0.0-alpha.4` | verificato-software |
