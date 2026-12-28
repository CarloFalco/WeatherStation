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
| `lib/drivers/` | BME280, AS5600, INA3221, sonda, LoRa, ramo 3V3_SW, contatori a impulsi, LittleFS |
| `data/config.ini` | configurazione caricata su LittleFS |
| `test/` | test Unity eseguiti sul PC |

## Compilazione e controlli

Dalla radice del repository (Windows, ambiente virtuale del progetto):

```
.venv\Scripts\python.exe scripts/check.py               # tutto: 3 build, SYS-05, configurazione, test, budget
.venv\Scripts\python.exe scripts/check.py --skip-build  # senza build: circa un minuto
.venv\Scripts\pio.exe run -d firmware -e station-release
```

Ambienti: `station` (log sulla seriale), `station-release` (senza log, da usare sul campo),
`gateway`, `native` (test).

`check.py` copia i binari in `dist/` (`<env>-firmware.bin`, `<env>-firmware.factory.bin`). La cartella
di lavoro di PlatformIO è `.pio/` nella radice del repository, non in `firmware/`: PlatformIO calcola
un checksum sui sorgenti sotto `src_dir` e, con le librerie scaricate lì dentro, cancellava i binari
degli altri ambienti a ogni build.

**Versione**: si imposta solo in `platformio.ini`, sezione `[firmware]`, `version` (max 14 caratteri).

## Caricamento sulle schede (lo fa l'utente)

Alimentare la DevKit da **una sola** sorgente: con USB collegato aprire JP_PWR sul PCB e
rimettere il jumper J5; per il funzionamento dal PCB togliere J5 e chiudere JP_PWR (D-008).
Collegare l'antenna LoRa prima di accendere. Dalla cartella `firmware`:

1. Stazione: controllare `data/config.ini`, poi
   `pio run -e station -t upload` e `pio run -e station -t uploadfs`.
   Dopo il collaudo ripetere il primo comando con `-e station-release`.
2. Base: copiare `gateway/secrets.h.example` in `gateway/secrets.h`, compilarlo, poi
   `pio run -e gateway -t upload`.
   Con J5 tolto usare **solo** `station-release`: l'ambiente `station` tiene attiva la UART0
   (GPIO16), che alimenterebbe il CP2102N spento. In `station-release` UART0 viene scollegata e i
   messaggi della ROM disattivati; TX resta comunque alto dal reset all'avvio dell'applicazione
   (ROM e bootloader), e questo non si può evitare dal firmware.
3. Log: `pio device monitor`. La stazione dorme quasi sempre: i messaggi compaiono al risveglio.

`secrets.h` è ignorato da git: non versionarlo.

| Voce di `secrets.h` | Significato |
|---------------------|-------------|
| `WIFI_SSID`, `WIFI_PASSWORD` | rete a 2,4 GHz |
| `MQTT_HOST`, `MQTT_PORT` | broker Mosquitto (IP o nome, 1883) |
| `MQTT_USER`, `MQTT_PASSWORD` | lasciare `""` se il broker è anonimo |

## `config.ini`

Letto a ogni accensione o reset (non ai risvegli dal deep sleep). Un valore non valido viene
scartato e resta il default; le chiavi sconosciute sono ignorate; `;` e `#` iniziano un commento.

| Sezione | Chiave | Default | Limiti | Note |
|---------|--------|---------|--------|------|
| station | `id` | ws-01 | 1-12 caratteri `A-Z a-z 0-9 - _` | unico per stazione |
| station | `interval_s` | 600 | 60-86400 | alzato da solo se supera l'1% di duty cycle (74 s a SF7) |
| sensors | `rain_mm_per_pulse` | 0.4743 | 0.001-10 | |
| sensors | `wind_mps_per_hz` | 0.667 | 0.001-20 | |
| sensors | `wind_window_ms` | 3000 | 1000-10000 | incide sul consumo |
| sensors | `north_offset_deg` | 0 | -360-360 | angolo letto con la banderuola verso Nord |
| sensors | `wind_dir_invert` | 0 | 0-1 | 1 se l'angolo cala girando in senso orario |
| sensors | `anemo_pullup` | internal | internal, external | vedi "Pull-up dell'anemometro" |
| sensors | `soil_raw_dry`, `soil_raw_wet` | 3000, 1300 | 1-4094 | letture ADC in aria e in acqua (log "soil raw") |
| sensors | `soil_raw_min` | 200 | 0-4094 | sotto questa lettura la sonda è assente e `soil` viene omesso; deve stare sotto entrambe le tarature |
| sensors | `shunt_mohm` | 100 | 1-1000 | |
| radio | tutte | spec 03 | banda 868,0-868,6 MHz, max 14 dBm | la base usa i valori fissi della spec: non cambiarli da soli |

**Tasto reset**: premuto per 3 s riscrive `config.ini` con i default e invia subito una misura.
Dopo il ripristino l'id torna `ws-01`.

## Comportamento della stazione

- Un ciclo ogni `interval_s`, con scadenze su una griglia fissa: durata del ciclo e risvegli
  per pioggia non la spostano.
- I risvegli per pioggia contano l'impulso e tornano a dormire per il tempo residuo.
- La pioggia resta in RTC RAM finché la base non conferma; si sottraggono solo gli impulsi inviati.
- Contatto pioggia o tasto bloccato chiuso: non risveglia più la stazione a livello basso. Per la
  pioggia resta un solo risveglio alla riapertura, che riabilita il conteggio; per il tasto si
  ricontrolla al risveglio successivo. L'esclusione vale anche per un contatto che rimbalza di continuo (oltre 200 risvegli per periodo).
- Batteria sotto 3,3 V: nessuna trasmissione, sonno di 1 h. Se l'INA3221 manca la tensione è
  ignota e la stazione continua a trasmettere.
- Reset per watchdog, panic o brownout: il ciclo viene saltato e si dorme un periodo intero.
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
