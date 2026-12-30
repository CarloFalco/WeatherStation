# Changelog

Formato [Keep a Changelog](https://keepachangelog.com/it/1.1.0/), versioni [SemVer](https://semver.org/lang/it/).

## [Non rilasciato]

## [4.0.0-alpha.5] - 2026-12-30
La scheda cambia: i gerber di `alpha.4` sono superati.
### Aggiunto
- PCB rev 3.0 (100x121 mm): caricatore solare CN3791, protezione della cella e dall'inversione, blocco della carica al gelo, modulo RFM95W saldato, attacco d'antenna U.FL o SMA.
- Tensione del pannello (`vp`) nei dati e in Home Assistant.
### Cambiato
- BAV99 al posto delle coppie di 1N4148; batteria solo su connettore JST; fusibile da 2 A.
- INA3221 (CJMCU-3221) usato senza modifiche: `ipan` ora è la corrente di carica. Frame fino a 255 byte: aggiornare insieme stazione e ricevitore.
- Guide di cablaggio, montaggio e collaudo riscritte.
### Corretto
- Un guasto dell'ADC o una corrente fuori scala non producono più valori falsi.
### Rimosso
- Morsetti per il caricatore esterno e per la batteria, header della radio.
### Limiti noti
- Nulla è stato provato su hardware. Le parti stampate del contenitore vanno rifatte per questa scheda: non sono incluse.

## [4.0.0-alpha.4] - 2026-12-29
Riunisce le fasi 1, 2 e 3 (D-040): `alpha.2` e `alpha.3` non sono state pubblicate.
### Aggiunto
- PCB 100x121 mm con morsetti a vite, file di fabbricazione, checklist prima dell'ordine, guida ai cablaggi.
- Firmware completo di stazione e ricevitore, immagine LittleFS, test con guasti simulati.
- Manuale di montaggio e procedura di collaudo (parte sul contenitore da completare).
### Cambiato
- Protocollo v2: campi `rc` e `rk`, frame fino a 250 byte. Stazione e ricevitore vanno aggiornati insieme.

## [4.0.0-alpha.1] - 2026-12-28
### Aggiunto
- Specifica v4 (`docs/spec/`), parametri utente, agenti di sviluppo.
- Scaffold firmware (stazione, base, test native), `scripts/check.py`, CI, budget energetico preliminare.
- Anteprima, non ancora chiusa dalle rispettive verifiche di fase: schema elettrico, firmware di stazione e base, parti CAD dei sensori.
### Rimosso
- Progetto ESP32-S3 v3 (archiviato in `archive/esp32-s3-v3.0.0-alpha.5`).
