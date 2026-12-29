# 02 - Firmware

## Stack
PlatformIO con piattaforma **pioarduino** (la piattaforma espressif32 ufficiale non offre Arduino per il C6), Arduino core 3.x, versione bloccata:
`platform = https://github.com/pioarduino/platform-espressif32/releases/download/55.03.39/platform-espressif32.zip`
(se esiste una release stabile più recente e compila, usarla e annotarlo). Librerie: RadioLib, ArduinoJson 7; versioni bloccate. I sensori I2C hanno driver propri con attese limitate.
Ambienti: `station`, `station-release`, `gateway`, `native` (test Unity).

## Struttura
```
firmware/
  platformio.ini
  station/   main, config/pins.h
  gateway/   main
  lib/logic/     C++ puro, senza Arduino.h, coperto da test native
  lib/drivers/   sensori, LoRa, alimentazione
  lib/protocol/  codifica/decodifica condivisa tra stazione e base
  data/config.ini
  test/
```

## Ciclo della stazione
1. Causa del risveglio. Pioggia: conta, torna a dormire per il tempo residuo (< 0,5 s, radio spenta).
2. Accendi 3V3_SW, attendi la stabilizzazione, leggi i sensori I2C e la sonda.
3. Campiona il vento (default 3 s) in light sleep tra gli impulsi: media e raffica.
4. Spegni 3V3_SW: prima chiudi I2C e metti SDA/SCL in ingresso.
5. Trasmetti, attendi ACK, eventuale ritentativo.
6. Radio in sleep, deep sleep fino al ciclo successivo (periodo fisso, senza deriva).

## Comportamenti
- Contatori pioggia e sequenza in RTC RAM; la pioggia si azzera solo dopo consegna confermata.
- Antirimbalzo su tutti gli ingressi a impulsi; impulsi di pioggia contati anche da sveglio.
- Ingresso di sveglia bloccato basso: escluso per quel ciclo, mai un loop di risvegli.
- Batteria < 3,3 V: niente trasmissione, sonno di 1 h.
- Watchdog sull'intero ciclo; qualunque errore porta comunque al deep sleep.
- Scadenza software del ciclo (15-20 s con la configurazione di default); il watchdog interviene 10 s dopo.
- Guasti ripetuti (D-033): la fase in corso è salvata in RTC. Dopo un blocco la fase colpevole si salta per 1 ciclo, poi si ritenta;
  se fallisce ancora la pausa raddoppia, fino a 144 cicli. Ogni fase ha il suo livello, che cala di uno ogni 24 esecuzioni riuscite.
  Il sonno dopo un blocco è di 2, 4, 8 periodi, al massimo 1 h. Prima di ogni sonno la radio è in sleep e 3V3_SW è spento.
- `config.ini` non leggibile, senza un `id` valido o con la taratura della pioggia respinta: niente trasmissione con i default; si riprova con pausa crescente. File assente = default validi.
- INA3221 assente con ultima tensione nota sotto 3,3 V: niente trasmissione per 24 cicli, poi si riprende.
- Dopo 3 cicli senza ACK si trasmette una volta sola; il ritentativo torna al primo ACK.
- Contatto pioggia che rimbalza di continuo (oltre 1000 mm/h equivalenti per un periodo): sveglia sospesa fino al ciclo successivo, poi per 1, 3, 7, 15 periodi; quei periodi non hanno pioggia valida e `rain` si omette.
- Tasto reset premuto 3 s: ripristina la configurazione di default anche se la lettura è in pausa; la scrittura si ritenta finché riesce.
- Configurazione in `/config.ini` su LittleFS: id, intervallo, mm per impulso, m/s per Hz, offset nord, taratura sonda, shunt, parametri radio.

## Ricevitore base
- Riceve, valida (id, seq, formato), risponde con ACK, pubblica su MQTT `meteo/<id>/state` (JSON, retained).
- MQTT discovery di Home Assistant per ogni campo; scarta i duplicati per `seq`; aggiunge RSSI e SNR.
- WiFi e broker in `secrets.h` (ignorato da git, con `secrets.h.example`). Riconnessione automatica.
- Scheda da `parametri.yaml` (`gateway.board`), pinout in un header dedicato.

## Qualità
- `scripts/check.py` (multipiattaforma): build di tutti gli ambienti, `pio test -e native`, `energy_budget.py`. Deve essere verde prima di ogni commit di firmware.
- Test native minimi: protocollo (andata/ritorno, campi assenti, messaggi corrotti), pioggia, vento, umidità terreno, stato batteria.
- Commenti Doxygen in inglese; documentazione in italiano. CI GitHub Actions: check + binari allegati alla release.
