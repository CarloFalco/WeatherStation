# 00 - Requisiti

Verifica: T = test automatico, A = analisi/calcolo, U = prova fisica dell'utente.

## Sistema
| ID | Requisito | Ver. |
|----|-----------|------|
| SYS-01 | Stazione esterna a batteria con ESP32-C6-DevKitC-1 e radio SX1276 868 MHz | U |
| SYS-02 | Ricevitore base (ESP32 + SX1276) che pubblica su MQTT (Mosquitto locale) con discovery per Home Assistant | T,U |
| SYS-03 | Più stazioni sulla stessa base, distinte da `id` | T |
| SYS-04 | Autonomia >= 12 mesi CON SOLA BATTERIA (pannello scollegato), invio ogni 10 minuti | A,U |
| SYS-05 | Nessun OTA (né WiFi né LoRa). La stazione non usa WiFi, BLE, Zigbee | T |
| SYS-06 | Montaggio su palo, diametro da `parametri.yaml` (default 40 mm) | U |

## Sensori
| ID | Grandezza | Sensore | Collegamento |
|----|-----------|---------|--------------|
| SEN-01 | Temperatura, umidità, pressione | modulo BME280 | RJ, I2C |
| SEN-02 | Direzione vento | AS5600 + magnete diametrale | RJ, I2C |
| SEN-03 | Velocità vento | anemometro a impulsi con reed | RJ, digitale |
| SEN-04 | Pioggia | pluviometro a impulsi con reed (contatto pulito) | RJ, digitale, sveglia da deep sleep |
| SEN-05 | Umidità terreno | sonda capacitiva analogica | RJ, ADC |
| SEN-06 | Tensione/corrente pannello, batteria, carico | modulo INA3221 (CJMCU-3221) + partitore su ADC per la tensione del pannello | RJ (I2C) + fili ai morsetti del PCB |

Un sensore guasto o assente non blocca il ciclo: i suoi campi vengono omessi, mai inventati.

## Produzione
| ID | Requisito | Ver. |
|----|-----------|------|
| PRD-01 | PCB progettato in KiCad, da zero; il vecchio schema è solo un riferimento | T |
| PRD-02 | Saldatura completa a mano dell'utente: foro passante, header, connettori RJ e SMD con piedini accessibili allo stagnatore. Vietati i contenitori con contatti o piazzola termica obbligatoria sotto (QFN, SON, BGA) (D-044) | A |
| PRD-06 | Caricatore solare integrato sul PCB: pannello e batteria si collegano direttamente alla scheda. Unico modulo di alimentazione esterno: INA3221 (D-044) | A,U |
| PRD-03 | JLCPCB produce solo il circuito nudo; l'ordine lo invia l'utente | U |
| PRD-04 | Parti stampabili in ASA/PETG (ABS, nylon-CF ammessi); la stampa la fa l'utente | A,U |
| PRD-05 | Tutto versionato in git con release SemVer su GitHub | T |

## Fuori perimetro
OTA, WiFi sulla stazione, app mobile, LoRaWAN, assemblaggio SMT.

## Scelte già fatte che l'utente può cambiare
- Pluviometro: ACQUISTATO, quindi niente CAD. Anemometro: stampato con reed. Si cambiano in `parametri.yaml` (`cad.*.produci`).
- Ricevitore base incluso nel progetto.
