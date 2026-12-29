# Tracciabilità dei requisiti

Stati: `aperto`, `progettato`, `verificato-software`, `validato-hardware` (solo l'utente).

| ID | Requisito (sintesi) | Ver. | Realizzato in | Prova eseguita | Stato |
|----|---------------------|------|---------------|----------------|-------|
| SYS-01 | Stazione a batteria ESP32-C6-DevKitC-1 + SX1276 868 MHz | U | | | aperto |
| SYS-02 | Base LoRa→MQTT con discovery Home Assistant | T,U | | | aperto |
| SYS-03 | Più stazioni distinte da `id` | T | | | aperto |
| SYS-04 | Autonomia >= 12 mesi a sola batteria, invio ogni 10 min | A,U | `tools/energy_budget.py` | budget calcolato: 20,9 mesi nominale, 13,7 con autoscarica 2%/mese, 9,1 con 5%/mese, 10,1 caso peggiore | progettato |
| SYS-05 | Nessun OTA, niente WiFi/BLE/Zigbee sulla stazione | T | | | aperto |
| SYS-06 | Montaggio su palo (diametro da parametri) | U | | | aperto |
| SEN-01 | BME280 T/RH/P | | | | aperto |
| SEN-02 | AS5600 direzione vento | | | | aperto |
| SEN-03 | Anemometro reed | | | | aperto |
| SEN-04 | Pluviometro reed, sveglia da deep sleep | | | | aperto |
| SEN-05 | Sonda capacitiva terreno | | | | aperto |
| SEN-06 | INA3221 pannello/batteria/carico | | | | aperto |
| PRD-01 | PCB KiCad da zero | T | | | aperto |
| PRD-02 | Solo THT, header, RJ | A | | | aperto |
| PRD-03 | JLCPCB circuito nudo, ordine dell'utente | U | | | aperto |
| PRD-04 | Parti in ASA/PETG | A,U | | | aperto |
| PRD-05 | Git + release SemVer su GitHub | T | | | aperto |
