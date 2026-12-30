# Firmware WeatherStation v4

Stazione (ESP32-C6 + SX1276, a batteria) e ricevitore base LoRa -> MQTT.
Specifiche: `docs/spec/02-firmware.md` e `docs/spec/03-protocollo-lora.md`.
Stato: **verificato-software** (build e test native). Nulla è stato provato sull'hardware.

## Struttura

| Cartella | Contenuto |
|----------|-----------|
| `station/` | ciclo della stazione, `config/pins.h`, `partitions.csv` (una sola app, nessuno slot OTA) |
| `gateway/` | ricevitore base, `pins_gateway.h`, `secrets.h.example` |
| `lib/protocol/` | telemetria e ACK, condivisi |
| `lib/logic/` | C++ puro: pioggia, vento, terreno, batteria, tempi di sonno, configurazione, duplicati, discovery |
| `test/sim/` | scheda simulata (orologio, GPIO, I2C, radio, RTC) su cui `test_station` esegue i driver e `station/main.cpp` |
| `lib/drivers/` | BME280, AS5600, INA3221, sonda, LoRa, ramo 3V3_SW, contatori a impulsi, LittleFS |
| `data/config.ini` | configurazione caricata su LittleFS |
| `test/` | test Unity eseguiti sul PC |

## Compilazione e controlli

Dalla radice del repository (Windows, ambiente virtuale del progetto):

```
.venv\Scripts\python.exe scripts/check.py               # tutto: 3 build, SYS-05, configurazione, test, budget
.venv\Scripts\python.exe scripts/check.py --skip-build  # senza build: usa gli ELF dell'ultima
.venv\Scripts\pio.exe run -d firmware -e station-release
```

Ambienti: `station` (log sulla seriale), `station-release` (senza log, da usare sul campo),
`gateway`, `native` (test).

`check.py` copia i binari in `dist/` (`<env>-firmware.bin`, `<env>-firmware.factory.bin`). La cartella
di lavoro di PlatformIO è `.pio/` nella radice del repository, non in `firmware/`: PlatformIO calcola
un checksum sui sorgenti sotto `src_dir` e, con le librerie scaricate lì dentro, cancellava i binari
degli altri ambienti a ogni build.

C'è anche `dist/station-littlefs.bin`, l'immagine del file system con `data/config.ini`.

**Versione**: si imposta solo in `platformio.ini`, sezione `[firmware]`, `version` (max 14 caratteri).

## Caricamento sulle schede (lo fa l'utente)

Alimentare la DevKit da **una sola** sorgente: con USB collegato aprire JP1 sul PCB e
rimettere il jumper J5; per il funzionamento dal PCB togliere J5 e chiudere JP1 (D-008).
Collegare l'antenna LoRa prima di accendere. Dalla cartella `firmware`:

1. Stazione: controllare `data/config.ini`, poi
   `pio run -e station -t upload` e `pio run -e station -t uploadfs`.
   Dopo il collaudo ripetere il primo comando con `-e station-release`.
   **Senza configurazione la stazione tace**: non basta caricare il firmware, serve anche `uploadfs`.
2. Base: copiare `gateway/secrets.h.example` in `gateway/secrets.h`, compilarlo, poi
   `pio run -e gateway -t upload`.
   Con J5 tolto usare **solo** `station-release`: l'ambiente `station` tiene attiva la UART0
   (GPIO16), che alimenterebbe il CP2102N spento. In `station-release` UART0 viene scollegata e i
   messaggi della ROM disattivati; TX resta comunque alto dal reset all'avvio dell'applicazione
   (ROM e bootloader), e questo non si può evitare dal firmware.
3. Log: `pio device monitor`. La stazione dorme quasi sempre: i messaggi compaiono al risveglio.

### Dai binari della release

`station-littlefs.bin` contiene la configurazione di default (id `ws-01`), sufficiente per una sola
stazione. Con esptool 5 (scheda alimentata da USB, `PORTA` = per esempio COM5):

```
esptool --chip esp32c6 --port PORTA write-flash 0x0 station-release-firmware.factory.bin 0x310000 station-littlefs.bin
```

`0x310000` è l'inizio della partizione `spiffs` in `station/partitions.csv`. Per personalizzarla
modificare `data/config.ini` e rigenerare l'immagine con `pio run -e station -t buildfs`
(risultato in `.pio/build/station/littlefs.bin`), oppure caricarla direttamente con `-t uploadfs`.

### La stazione non trasmette

Non c'è un'indicazione luminosa: l'unico LED della scheda è su GPIO8, che non va usato, e la seriale è
spenta in `station-release`. Per capire il motivo caricare l'ambiente `station` con J5 montato e leggere
il log all'avvio:
- `config result 2`: file system o file illeggibile, oppure senza un `id` e una taratura validi (la riga
  riporta quanti valori sono stati respinti e il numero della prima riga errata);
- `low battery`: batteria sotto 3,3 V.

`secrets.h` è ignorato da git: non versionarlo.

| Voce di `secrets.h` | Significato |
|---------------------|-------------|
| `WIFI_SSID`, `WIFI_PASSWORD` | rete a 2,4 GHz |
| `MQTT_HOST`, `MQTT_PORT` | broker Mosquitto (IP o nome, 1883) |
| `MQTT_USER`, `MQTT_PASSWORD` | lasciare `""` se il broker è anonimo |

## `config.ini`

Letto a ogni accensione o reset (non ai risvegli dal deep sleep). `;` e `#` iniziano un commento.

- **Obbligatorio un `id` valido.** Se manca o viene respinto (per esempio `tetto nord`, con lo spazio)
  il file è considerato errato e la stazione non trasmette.
- Anche una `rain_mm_per_pulse` presente ma respinta (per esempio `0,2` con la virgola) blocca la
  trasmissione: usare il default falserebbe la pioggia in silenzio. Se manca del tutto vale 0.4743.
- Ogni altro valore respinto usa il default e viene segnalato solo nel log seriale. Attenzione alle
  tarature di vento, sonda e shunt: controllare il log dopo ogni modifica.
- Le chiavi sconosciute, quindi anche quelle scritte male, sono ignorate e contate nel log.

| Sezione | Chiave | Default | Limiti | Note |
|---------|--------|---------|--------|------|
| station | `id` | ws-01 | 1-12 caratteri `A-Z a-z 0-9 - _` | unico per stazione |
| station | `interval_s` | 600 | 60-86400 | alzato da solo se supera l'1% di duty cycle (80 s a SF7) |
| sensors | `rain_mm_per_pulse` | 0.4743 | 0.01-10 | inviato alla base nel campo `rk` |
| sensors | `wind_mps_per_hz` | 0.667 | 0.001-20 | |
| sensors | `wind_window_ms` | 3000 | 1000-10000 | incide sul consumo |
| sensors | `north_offset_deg` | 0 | -360-360 | angolo letto con la banderuola verso Nord |
| sensors | `wind_dir_invert` | 0 | 0-1 | 1 se l'angolo cala girando in senso orario |
| sensors | `anemo_pullup` | internal | internal, external | vedi "Pull-up dell'anemometro" |
| sensors | `soil_raw_dry`, `soil_raw_wet` | 3000, 1300 | 1-4094 | letture ADC in aria e in acqua (nel log, `soil adc 1 raw ...`) |
| sensors | `soil_raw_min` | 200 | 0-4094 | sotto questa lettura la sonda è assente e `soil` viene omesso; deve stare sotto entrambe le tarature |
| sensors | `shunt_mohm` | 100 | 1-1000 | |
| radio | tutte | spec 03 | banda 868,0-868,6 MHz, max 14 dBm | la base usa i valori fissi della spec: non cambiarli da soli |

**Se il file non si legge** (file system guasto o mai caricato con `uploadfs`, file illeggibile o errato) la
stazione **non trasmette**: usare l'id e la taratura di default darebbe dati sbagliati che sembrano
buoni. Ci riprova dopo 1, 2, 4 ... cicli, fino a uno al giorno, e intanto conta la pioggia. Se aveva già
una configurazione valida continua a usarla. File system a posto ma senza `config.ini`: i default sono
legittimi e si trasmette. Vie d'uscita: ripetere `uploadfs`, oppure premere il tasto reset per 3 s.

**Tasto reset**: premuto per 3 s riscrive `config.ini` con i default, formattando il file system se
serve, e invia subito una misura. Se la scrittura fallisce si ritenta nei cicli successivi.
Dopo il ripristino l'id torna `ws-01`.

## Comportamento della stazione

- Un ciclo ogni `interval_s`, con scadenze su una griglia fissa: durata del ciclo e risvegli
  per pioggia non la spostano.
- I risvegli per pioggia contano l'impulso e tornano a dormire per il tempo residuo.
- La pioggia resta in RTC RAM finché la base non conferma; si sottraggono solo gli impulsi inviati.
- Contatto pioggia o tasto bloccato chiuso: non risveglia più la stazione a livello basso. Per la
  pioggia resta un solo risveglio alla riapertura, che riabilita il conteggio; per il tasto si
  ricontrolla al risveglio successivo. L'esclusione vale anche per un contatto che rimbalza di continuo (oltre 1000 mm/h
  equivalenti, minimo 100 risvegli per periodo): se si ripete la pausa cresce a 1, 3, 7, 15 periodi.
- Gli impulsi di quei periodi non sono pioggia: vengono scartati e `rain` manca dal frame (in Home
  Assistant "sconosciuto"). Sotto il tetto un contatto difettoso resta indistinguibile dalla pioggia.
- Gli impulsi contati durante un ciclo partono con il frame successivo.
- Batteria sotto 3,3 V: nessuna trasmissione, sonno di 1 h. Se l'INA3221 smette di
  rispondere vale l'ultima tensione nota: se era bassa la stazione tace per 24 cicli (un giorno), poi
  riprende a trasmettere. Se la tensione non è mai stata nota trasmette.
- Il ciclo ha una scadenza software (15,6 s di default); il watchdog scatta 10 s dopo.
- Reset per watchdog, panic o brownout: il ciclo viene saltato e si dorme 2, 4 o 8 periodi (al massimo
  1 h). La fase in corso viene saltata per 1 ciclo, poi ritentata; se fallisce ancora la pausa raddoppia,
  fino a 144 cicli (un giorno). Ogni fase ha la sua pausa e le altre continuano a lavorare. Il livello
  scende di uno ogni 24 esecuzioni riuscite, così un guasto a intermittenza mantiene pause lunghe.
  Con la radio saltata non arrivano dati, ma la pioggia resta.
- Prima di ogni sonno la radio viene messa in sleep e il modo riletto dal chip. Se è questa operazione a
  bloccarsi si ritenta dopo 0, 1, 2, 4, al massimo 8 cicli; intanto la radio può restare a 1,6 mA.
- Dopo 3 guasti fuori da ogni fase la stazione dorme soltanto, 1 h alla volta, senza sveglia per la pioggia.
- Il reset manuale della scheda azzera tutte le pause e rilegge `config.ini`.
- DIO0 rotto (fisso alto o basso) non ferma il collegamento: gli eventi si leggono dal registro IRQ.
- Dopo 3 cicli senza ACK si trasmette una volta sola, fino al primo ACK.
- Tasto premuto durante il ciclo: se lo è ancora alla fine, i 3 s si valutano prima di dormire.
- Un sensore che non risponde o dà un valore impossibile viene omesso. L'anemometro è un semplice
  contatto: scollegato è indistinguibile da vento nullo.

### Pull-up dell'anemometro (`anemo_pullup`, jumper JP4)

Se il rotore si ferma col reed chiuso, un pull-up sempre alimentato consuma di continuo.

| R10 (100k) | JP4 | `anemo_pullup` | GPIO3 fuori dalla misura | Consumo in deep sleep |
|------------|-----|----------------|--------------------------|-----------------------|
| non montata | aperto | `internal` (default) | pull-down interno | nessuno, reed aperto o chiuso |
| montata | 2-3 (3V3_SW) | `external` | nessun pull, ingresso disattivato: la 100k lo tiene a 0 V | nessuno, reed aperto o chiuso |
| montata | 1-2 (3V3 fisso) | `external` | nessun pull, ingresso disattivato: la 100k lo tiene a 3,3 V | 0 a reed aperto, **33 uA** (0,8 mAh/giorno) a reed chiuso |

Con R10 montata su 3V3 fisso e `internal` il pull-down assorbirebbe circa 23 uA continui a reed aperto:
la chiave deve corrispondere al montaggio. Durante la misura, a reed chiuso: circa 72 uA con
`internal`, 33 uA con `external`. Valori calcolati (pull interni 45 kohm tipici), da misurare.
Il tempo morto di 2 ms copre entrambi i casi.

**Attenzione**: con `external` ma senza R10 l'ingresso resta flottante durante la misura e il vento è
inaffidabile, senza che il firmware se ne accorga. Non c'è un controllo automatico: per vedere se R10
c'è bisognerebbe confrontarla col pull-down interno (45 kohm tipici, senza limiti dichiarati), e 100k
contro 45k danno circa 1 V, sotto la soglia di livello alto (2,5 V): i due casi si leggono uguali.

### Alimentazione: INA3221 e pannello (D-045)

Sul modulo CJMCU-3221 i tre IN+ sono uniti su POW: una corrente che esce da POW è positiva.

| Campo | Origine | Segno |
|-------|---------|-------|
| `iload` | CH1 | consumo della stazione, positivo |
| `ibat` | CH2 | positivo in carica, negativo in scarica |
| `ipan` | -CH3 | corrente data dal caricatore, lato batteria: non è la corrente del pannello |
| `vbat` | tensione di CH2 | |
| `vp` | GPIO4 con partitore | decimi di volt via radio, volt su MQTT |

- `vbat` si legge su CH2 perché l'INA3221 la misura su IN-, cioè direttamente sul polo della batteria. Resta
  valida se un jumper POW-CHx scavalca lo shunt e se manca il filo CH2 (lo shunt lega IN- a POW).
- Se funziona tutto, `ipan` = `ibat` + `iload`, a meno degli errori di misura: utile al collaudo.
- Con il jumper POW-CHx inserito e il modulo montato la corrente di quel canale risulta circa 0. Lo stesso
  se manca un filo CHx: il firmware non può distinguerlo da una corrente nulla.
- `vp`: il rapporto del partitore è la costante `VPAN_DIVIDER` in `station/config/pins.h`: 9,333, cioè
  100 kohm + 12 kohm sul PCB, ±1,8%. L'errore dell'ADC, 40 mV secondo il datasheet, vale 0,37 V sul pannello.
  I 100 nF tra GPIO4 e GND (C25) sono necessari: senza, il partitore ad alta impedenza darebbe letture
  basse. Valore 0 = notte o pannello scollegato; fuori scala = campo omesso.
- Con la carica bloccata dalla temperatura (cella sotto circa 0 °C o sopra circa 60 °C, D-048 e D-051) `vp` legge circa
  0,6 V in meno del pannello: Q5 conduce solo attraverso il suo diodo interno. Il firmware non corregge.

### Pioggia

La base calcola la pioggia nuova come differenza di `rc` per `rk`: ACK o frame persi non creano né
doppioni né buchi. Usa `rain` solo per il primo frame dopo un proprio riavvio, con firmware vecchio o se
la stazione ha perso l'alimentazione. Oltre 999,99 mm in sospeso (base spenta per mesi) il frame copre
solo gli impulsi rappresentabili, anche in `rc`, e il resto arriva con i frame successivi.

## Base e Home Assistant

- `meteo/<id>/state` (retained): campi della telemetria più `rssi`, `snr`, `rain_total`.
- `rain` è la pioggia nuova dell'ultimo invio, ripulita da quella già ricevuta (campo `rc`, D-027); `rain_total` è la somma da quando la base è accesa
  (riparte da zero al riavvio, gestito da Home Assistant con `total_increasing`): per le statistiche
  usare questa.
- `meteo/gateway/status`: `online` / `offline`.
- Discovery automatica in `homeassistant/sensor/<id>/<campo>/config`. Le entità diventano non
  disponibili dopo 7800 s senza dati: con `interval_s` maggiore cambiare `kExpireAfterS`.
- Fino a 8 stazioni. I duplicati ricevono l'ACK ma non vengono pubblicati.
- Senza rete la base continua a confermare: resta in memoria solo l'ultimo stato di ogni stazione,
  mentre `rain_total` non perde pioggia.

## SYS-05

`tools/check_no_radio.py` controlla sorgenti, tabella delle partizioni e simboli dei due ELF
della stazione. È un controllo statico: i limiti sono descritti all'inizio dello script.
