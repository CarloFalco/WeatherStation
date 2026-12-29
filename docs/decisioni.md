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
| 2026-12-28 | D-008 | Nessun pad VMOD: il pin 3V3 di J1 è sulla rete ESP_3V3, lato modulo di J5 (schema DevKitC-1 v1.4). Con alimentazione dal PCB J5 va TOLTO (altrimenti si retro-alimenta l'LDO SGM2212 di bordo): da scrivere in serigrafia e nel manuale | `docs/riferimenti/esp32-c6-devkitc-1_schematic_v1.4.pdf`; da ricontrollare dal pcb-engineer in fase 1 | orchestratore |
| 2026-12-28 | D-009 | SENS_EN (GPIO10, non LP): l'hold in deep sleep non è garantito, il pull-down 100k sulla base dell'NPN resta obbligatorio e definisce lo stato spento | Datasheet ESP32-C6: GPIO in alta impedenza in sleep | orchestratore |
| 2026-12-28 | D-010 | Reed GPS14A senza datasheet del produttore: sede CAD dimensionata su 2,7x14 mm di parametri.yaml, alternative con datasheet Littelfuse FLEX-14/MASM-14, Standex-Meder KSK-GP | Nessun datasheet ufficiale trovato | orchestratore |
| 2026-12-28 | D-011 | Datasheet versionati in `docs/riferimenti/` (~26 MB) | CLAUDE.md richiede di citarli dal repository | orchestratore |
| 2026-12-28 | D-012 | Filtro ANEMO a 10 nF invece di 100 nF | Con pull-up 100k la salita dura circa 10 ms e taglia sopra ~30 m/s; la spec 01 chiede di verificarlo. Stesso footprint, reversibile | orchestratore |
| 2026-12-28 | D-013 | Schema, CAD sensori e firmware sviluppati in parallelo; i tag restano in ordine di fase, ognuno dopo il verificatore | Richiesta dell'utente | utente |
| 2026-12-28 | D-014 | Piattaforma pioarduino 55.03.313 (Arduino 3.3.13) al posto di 55.03.39 | Spec 02: usare la stabile più recente se compila; la serie 61.x (Arduino 4) è esclusa | orchestratore |
| 2026-12-28 | D-015 | `check.py` copia i binari in `dist/` dopo ogni build e fallisce se mancano; la CI li pretende | Il verificatore ha trovato che le build successive li cancellavano: release senza binari con CI verde | orchestratore |
| 2026-12-28 | D-016 | Inversione di polarità: N-MOSFET IRLZ44N sul ritorno batteria. Il negativo batteria non deve toccare il GND del PCB per altre strade | Perdita di pochi mV contro 0,2-0,4 V di uno Schottky | pcb-engineer |
| 2026-12-28 | D-017 | ESD: due 1N4148 per linea più resistenza serie; TVS SA5.0A solo su 3V3_SW | Il TVS può perdere fino a 600 uA: incompatibile con il riposo | pcb-engineer |
| 2026-12-28 | D-018 | Aggiunte: 100 ohm su SDA/SCL, 1k + 100 nF su SOIL_ADC, 100k su NSS/SCK/MOSI | Limitazione di corrente ESD, filtro ADC, ingressi radio mai flottanti in deep sleep | pcb-engineer |
| 2026-12-28 | D-019 | Footprint RJ Wayconn MJEA-660X1 (`da_confermare`) | Coincide con quello letto nel PDF del PCB v1.0 | pcb-engineer |
| 2026-12-28 | D-020 | ANEMO: pull-up interno del GPIO3 attivo solo durante la misura, resistenza esterna 100k prevista ma non montata | Problema segnalato dall'utente: il rotore può fermarsi col reed chiuso e il pull-up fisso assorbirebbe 33 uA continui. ANEMO non è una sorgente di sveglia. Sostituisce il pull-up fisso della spec 01 | orchestratore |
| 2026-12-28 | D-021 | Dove l'hardware ammette due soluzioni, predisporle entrambe con un jumper di scelta. Per ANEMO: 100k non montata, jumper JP4 verso 3V3 fisso o 3V3_SW | Indicazione dell'utente | utente |
| 2026-12-28 | D-022 | 3V3_SW resta acceso durante i 3 s di misura del vento (ciclo della spec 02 invariato) | Scartata la proposta di spegnerlo | utente |
| 2026-12-28 | D-023 | Aggiunti 10 uF accanto al pin 3V3 di J1 e 1 Mohm fra SOIL_ADC e GND | Verifica fase 1: senza J5 il modulo perde i condensatori di bordo; senza sonda l'ingresso era flottante | orchestratore |
| 2026-12-28 | D-024 | Cartella di lavoro PlatformIO in `.pio/` nella radice (`workspace_dir`) | Dentro `src_dir` faceva cancellare i binari a ogni cambio di ambiente | firmware-engineer |
| 2026-12-28 | D-025 | Impulsi con interrupt a livello alternato; stato in RTC no-init con CRC; dopo watchdog, panic o brownout il ciclo si salta | In light sleep il C6 si sveglia solo a livello; la pioggia deve sopravvivere al watchdog | firmware-engineer |
| 2026-12-28 | D-026 | MQTT con ESP-MQTT della piattaforma, in un task separato; duplicati = stesso `seq` entro 30 s | Nessuna libreria in più; il broker non ritarda gli ACK; una stazione riavviata non viene scartata | firmware-engineer |
| 2026-12-28 | D-027 | Protocollo: nuovo campo `rc` (contatore cumulativo impulsi pioggia, 16 bit); la base ricava la pioggia dalla differenza. Limite frame da 222 a 235 byte | Se si perdono entrambi gli ACK la stessa pioggia era contata due volte. 222 è un limite LoRaWAN, qui il punto-punto SX1276 arriva a 255 | orchestratore |
| 2026-12-28 | D-028 | `ibat` = CH2 - CH1 (positiva = carica); omessa se manca uno dei due canali | CH2 misura solo la corrente del caricatore e non può diventare negativa come richiede la spec 03 | orchestratore |
| 2026-12-28 | D-029 | `rain` con due decimali; `id` max 12 caratteri, `fw` max 14 | Con un decimale l'errore è circa 5% per impulso; la spec non fissava le lunghezze | firmware-engineer |
| 2026-12-28 | D-030 | Cuscinetti 608ZZ e barra M8 inox A2 per banderuola e anemometro; corpo sensore unico, due bracci uguali a quote diverse | Reperibili; attrito di spunto basso; meno pezzi diversi da stampare | cad-engineer |
| 2026-12-28 | D-031 | Anemometro: raggio coppe 70 mm, coppe 50 mm, 2 magneti 4x10 coricati, 2 impulsi per giro | Con fattore 3,0 (ipotesi) dà 0,660 m/s per Hz contro 0,667 di `parametri.yaml`; va tarato | cad-engineer |
| 2026-12-28 | D-032 | Protocollo: nuovo campo `rk` (mm per impulso tarati sulla stazione); pioggia nuova sulla base = `d` impulsi x `rk`. Limite frame 250 byte. Completa D-027 | La verifica di fase 2 ha mostrato che la base, deducendo la taratura dai frame, falsava la pioggia con valori diversi da 0,4743 mm | orchestratore |
| 2026-12-28 | D-033 | Guasti ripetuti: fase raggiunta e contatore in RTC, la fase colpevole si salta e il sonno si allunga; scadenza software del ciclo; niente ritentativo dopo più cicli senza ACK | Un singolo guasto (BME280 o DIO0) scaricava la batteria in circa 3 settimane | orchestratore |
| 2026-12-28 | D-034 | Interasse cuscinetti da 18 a 38 mm, telaio regolabile per l'AS5600 e dima di centraggio stampata | Disassamento nel caso peggiore da 0,45 a 0,241 mm (limite 0,25); margine stretto, vale solo con albero >= 7,95 mm e dima ben stampata | cad-engineer |
| 2026-12-28 | D-035 | Versionati `hardware/sbroglio/*.dsn` e `*.ses` | Su un clone Freerouting potrebbe produrre un tracciato diverso da quello verificato | orchestratore |
| 2026-12-28 | D-036 | Morsetti a vite sul PCB per pannello, caricatore, batteria e canali dell'INA3221; la scheda può superare 100x100 mm se necessario. J10 diventa ingresso batteria diretto (non più "da INA CH1") | Richiesta dell'utente: cablaggio tutto sulla scheda | utente |
| 2026-12-29 | D-037 | Gestione guasti con livello e pausa per ogni singola fase (1, 2, 4 ... 144 cicli); senza configurazione mai letta la stazione conta la pioggia ma non trasmette | Il contatore unico causava B4 e M5; trasmettere con id e taratura sbagliati falsa i dati | firmware-engineer |
| 2026-12-29 | D-038 | Fusibile da 3 A obbligatorio sul filo + della batteria, non sulla scheda | Parere del verificatore: sulla scheda non proteggerebbe il cavo fra cella e morsetto | orchestratore |
| 2026-12-29 | D-039 | Piazzole quadrate dei morsetti sul "-" lasciate così (N6), con avviso nella guida | Le scritte sono giuste; rigenerare i gerber richiederebbe una nuova verifica | orchestratore |
| 2026-12-29 | D-040 | Fasi 1, 2 e 3 pubblicate con un solo tag, `v4.0.0-alpha.4`; `alpha.2` e `alpha.3` non vengono creati | Sviluppate in parallelo (D-013): i commit intermedi contengono firmware bocciato dalla verifica e la CI ne allegherebbe i binari | orchestratore |
| 2026-12-29 | D-041 | `id` o taratura pioggia respinti in `config.ini` bloccano la trasmissione; gli altri valori errati usano il default e compaiono solo nel log | Dati attribuiti alla stazione sbagliata o pioggia falsata sono peggio del silenzio | firmware-engineer |
| 2026-12-29 | D-042 | Il cavo RJ di J12 (dati INA3221) resta dentro il contenitore; dal fondo escono 5 cavi sensori e il pannello | L'INA3221 è un modulo interno | cad-engineer |
| 2026-12-29 | D-043 | Contenitore dimensionato per una scheda fino a 113x128 mm | Limite del volume di stampa 220x220 | cad-engineer |
