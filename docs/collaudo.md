# Procedura di collaudo

> **Nulla è stato provato su hardware.** I "valori attesi" sono di progetto o calcolati, non misurati.
> Solo tu puoi dichiarare un requisito `validato-hardware`.

Montaggio: [`manuale-montaggio.md`](manuale-montaggio.md). Cablaggio: [`cablaggio-alimentazione.md`](cablaggio-alimentazione.md).

> ⚠️ **Regole**
> - Esegui le prove **in ordine**. Le prove di sicurezza (S) vengono prima di tutto: se una fallisce, fermati.
> - **Non provocare mai un guasto** per provarlo: niente inversioni, corti, cella scaricata a fondo o pannello sul morsetto sbagliato.
> - Tester in corrente (A, mA, µA) **solo in serie**, mai fra + e - di batteria, pannello o alimentazione.
> - Scollegare: prima il pannello, poi la batteria.

**Due assetti usati nelle prove**

| Nome | Impostazione | Serve per |
|------|--------------|-----------|
| Banco-log | firmware `station`, USB sulla porta UART. Con batteria: JP1 chiuso, J5 tolto, **USB sempre collegata** (senza USB il firmware `station` alimenterebbe il chip USB spento). Senza batteria: JP1 aperto, J5 montato | leggere il log |
| Campo | firmware `station-release`, JP1 chiuso, J5 tolto, USB scollegata | consumi e uso reale |

⛔ Mai JP1 chiuso + J5 montato + USB.

Per avere un ciclo subito premi il **reset della DevKit**. Non usare SW1: cancella la configurazione.
Per fare prove rapide puoi ridurre `interval_s` (effettivo non sotto 78 s); **rimettilo a 600** prima delle prove C (consumi) e del servizio.

---

## S. Sicurezza elettrica

### S-01 Controllo visivo
- **Scopo:** errori di montaggio prima di dare tensione.
- **Strumenti:** occhi, lente, tester.
- **Passi:** controlla fasce dei diodi (K in alto), + di C1, C4, C7, C17, verso di Q1, U2, Q2, Q3, R10 vuota, una sola fila montata su J17, reofori rifilati a 2,5 mm, nessun ponte di stagno.
- **Atteso:** tutto conforme (manuale fase 1; `hardware/README.md`).
- **Esito:** [ ] OK [ ] NO — note: ________

### S-02 Assenza di corti
- **Scopo:** escludere corti sulle alimentazioni.
- **Strumenti:** tester in continuità e diodi; scheda senza alimentazione.
- **Passi:** misura VBAT-GND, 3V3-GND, 3V3_SW-GND, + e - di J24.
- **Atteso:** nessun corto stabile (schema).
- **Esito:** [ ] OK [ ] NO

### S-03 Negativi separati dal GND
- **Scopo:** la protezione da inversione non deve essere scavalcata (D-016).
- **Strumenti:** tester.
- **Passi:** a tutto cablato ma **fusibile estratto e pannello scollegato**, cerca continuità fra un morsetto "-" (J24) e il punto GND. Sul caricatore, a modulo scollegato, verifica IN- unito a BAT-.
- **Atteso:** "-" e GND **senza continuità** (in prova diodi può leggere in un solo verso, diodo di Q1). IN- e BAT- in continuità.
- **Esito:** [ ] OK [ ] NO

### S-04 Polarità, fusibile, cella
- **Scopo:** evitare il corto di batteria attraverso il caricatore.
- **Strumenti:** tester in Vdc.
- **Passi:** 1) cella con protezione; 2) fusibile 3 A sul filo +, vicino alla cella; 3) a fusibile estratto, misura la polarità del cavo batteria lato cella e controlla che il filo + vada al "+" di J24 (o J10); 4) controlla le etichette dei fili su tutti i morsetti; 5) con la batteria su J10, controlla la polarità del cavo XH.
- **Atteso:** segni corretti (`cablaggio-alimentazione.md`).
- **Esito:** [ ] OK [ ] NO

### S-05 Tensione a vuoto del pannello
- **Scopo:** verificare il pannello prima di collegarlo.
- **Strumenti:** tester in Vdc, pannello **scollegato dalla scheda**, al sole.
- **Passi:** misura fra i due fili; annota segno e valore.
- **Atteso:** sotto 20 V (`PRIMA-DI-ORDINARE.md`); stimati circa 7,5 V, fino a 8,6 V a freddo.
- **Esito:** [ ] OK [ ] NO — V = ______

### S-06 Prima tensione senza DevKit
- **Scopo:** verificare LDO e interruttore dei sensori prima di inserire moduli.
- **Strumenti:** tester; alimentatore con limite di corrente o batteria **con fusibile**.
- **Passi:** manuale fase 2.2 (JP5 chiuso provvisorio, JP1 chiuso). Poi togli tutto, **compreso il cappuccio di JP5**.
- **Atteso:** 3V3 = 3,23-3,37 V (datasheet MCP1700, ±2%); 3V3_SW circa 0 V (spec 01).
- **Esito:** [ ] OK [ ] NO — 3V3 = ______ V

---

## V. Tensioni a stazione montata

### V-01 VBAT
- **Scopo:** caduta fra batteria e scheda.
- **Strumenti:** tester.
- **Passi:** pannello scollegato; misura ai morsetti della batteria (J24) e sul punto VBAT, riferiti al GND.
- **Atteso:** quasi uguali; cella fra 3,3 e 4,2 V. A riposo la caduta è piccola (Q1 circa 4 mV a 128 mA, `hardware/README.md`).
- **Esito:** [ ] OK [ ] NO — J24 = ______ VBAT = ______

### V-02 3V3
- **Strumenti:** tester, assetto Campo.
- **Passi:** misura 3V3-GND a riposo e durante un ciclo.
- **Atteso:** 3,23-3,37 V; mai sotto 3,0 V (minimo ESP32-C6).
- **Esito:** [ ] OK [ ] NO — ______ V

### V-03 3V3_SW spenta e accesa
- **Scopo:** il ramo sensori si accende solo durante il ciclo.
- **Strumenti:** tester.
- **Passi:** (facoltativo, per avere più tempo: `wind_window_ms = 10000`, poi rimetti 3000). Puntali su 3V3_SW e GND; guarda a riposo, poi premi il reset della DevKit.
- **Atteso:** a riposo circa 0 V; per qualche secondo circa 3,3 V (spec 01; la caduta su Q3 non è specificata).
- **Esito:** [ ] OK [ ] NO — spenta ______ accesa ______

---

## N. Sensori e avvio

### N-01 Configurazione e primo ciclo
- **Scopo:** `config.ini` caricato.
- **Strumenti:** PC, assetto Banco-log.
- **Passi:** reset; leggi il log.
- **Atteso:** riga `config result` diversa da 2, nessun valore `rejected`; riga JSON con `id` corretto (`firmware/README.md`).
- **Esito:** [ ] OK [ ] NO

### N-02 BME280 (SEN-01)
- **Strumenti:** termometro/igrometro di riferimento, pressione del meteo locale.
- **Passi:** dopo almeno qualche ciclo confronta `t`, `rh`, `p`.
- **Atteso:** campi presenti e plausibili. **Nessuna tolleranza definita nei documenti.** La pressione è quella della stazione (nessuna correzione di quota documentata).
- **Esito:** [ ] OK [ ] NO — t ____ rh ____ p ____

### N-03 AS5600 (SEN-02)
- **Strumenti:** banderuola montata.
- **Passi:** dopo la taratura del Nord (manuale), punta N, E, S, O e leggi `wd` a ogni ciclo.
- **Atteso:** circa 0, 90, 180, 270 (0 = Nord, orario, spec 03). Tolleranza non definita. `wd` assente = magnete non rilevato.
- **Esito:** [ ] OK [ ] NO — ____ / ____ / ____ / ____
- **Nota:** la verifica di AGC e magnitudine di `STAMPA.md` richiede di leggere i registri I2C: **il firmware non li mostra** (strumento mancante).

### N-04 Anemometro (SEN-03)
- **Strumenti:** tester; poi un ventilatore.
- **Passi:** 1) cavo scollegato dalla scheda, giro lento a mano: conta le chiusure; 2) ricollega, rotore fermo: leggi `ws`; 3) con ventilatore: leggi `ws`, `wg`.
- **Atteso:** 2 chiusure per giro (D-031); fermo `ws` = 0; in rotazione `ws` > 0 e `wg` >= `ws`. Un cavo staccato si legge come vento nullo.
- **Esito:** [ ] OK [ ] NO

### N-05 Pluviometro (SEN-04)
- **Passi:** dopo un ciclo confermato, fai 5 basculate lente a mano; aspetta il ciclo successivo.
- **Atteso:** `rc` aumenta di 5; `rain` = 5 x `rk` (circa 2,37 mm con 0,4743).
- **Esito:** [ ] OK [ ] NO — `rc` prima ____ dopo ____

### N-06 Sveglia da pioggia (SEN-04)
- **Scopo:** il contatto sveglia dal deep sleep senza accendere la radio.
- **Strumenti:** assetto Banco-log.
- **Passi:** attendi `sleep ...`; fai una basculata.
- **Atteso:** nuovo avvio con `ext1 0x2`, poi `sleep` con `rain pending` aumentato di 1 e nessuna riga `tx`. La pioggia arriva con il frame successivo (spec 02).
- **Esito:** [ ] OK [ ] NO

### N-07 Sonda terreno (SEN-05)
- **Passi:** in aria, poi in acqua fino alla linea incisa; leggi `soil` (nel log anche `soil raw`).
- **Atteso:** circa 0 in aria e circa 100 in acqua dopo la taratura.
- **Esito:** [ ] OK [ ] NO — aria ____ (raw ____) acqua ____ (raw ____)

### N-08 INA3221, tensione (SEN-06)
- **Passi:** confronta `vbat` con il tester sulla batteria.
- **Atteso:** circa uguali (risoluzione INA 8 mV; tolleranza non definita). `soc` è una stima.
- **Esito:** [ ] OK [ ] NO — `vbat` ____ tester ____

### N-09 Sensore assente
- **Scopo:** un sensore mancante non blocca il ciclo.
- **Passi:** **togli il fusibile** (pannello già scollegato), sfila la presa di un sensore I2C o della sonda, rimetti il fusibile. Alla fine ripristina allo stesso modo.
- **Atteso:** il frame arriva; i campi di quel sensore mancano, non sono inventati (spec 00).
- **Esito:** [ ] OK [ ] NO

### N-10 Pulsante SW1
- ⚠️ Riscrive la configurazione: esegui **prima** delle tarature, o ricarica poi `config.ini`.
- **Passi:** premi SW1 per 3 s.
- **Atteso:** arriva subito un frame con `id` `ws-01`; in Banco-log `defaults written to file: 1`.
- **Esito:** [ ] OK [ ] NO

---

## R. Radio e ricevitore (SYS-02)

### R-01 ACK
- **Strumenti:** base accesa; assetto Banco-log; log della base.
- **Passi:** reset della stazione.
- **Atteso:** stazione `tx 1/2: sent 1, ack 1`; base `<id> seq N rssi ... snr ...`. ACK circa 50 ms dopo, finestra 600 ms (spec 03).
- **Esito:** [ ] OK [ ] NO

### R-02 MQTT e Home Assistant (SYS-02)
- **Strumenti:** client MQTT sottoscritto a `meteo/#`, Home Assistant.
- **Passi:** ricevi un frame.
- **Atteso:** `meteo/gateway/status` = `online`; `meteo/<id>/state` con i campi, `rssi`, `snr`, `rain_total`; dispositivo "Stazione meteo <id>" creato da solo (`firmware/README.md`).
- **Esito:** [ ] OK [ ] NO

### R-03 Riconnessione del broker
- **Passi:** ferma Mosquitto; attendi almeno un frame (log base); riavvialo.
- **Atteso:** la base continua a confermare; alla riconnessione pubblica `online` e l'ultimo stato. `rain_total` non perde pioggia.
- **Esito:** [ ] OK [ ] NO

### R-04 Riconnessione del WiFi
- **Passi:** spegni il WiFi per qualche minuto, poi riaccendi.
- **Atteso:** la base si ricollega da sola (nuovo tentativo dopo 30 s senza rete) e ripubblica.
- **Esito:** [ ] OK [ ] NO

### R-05 Base spenta e riaccesa
- **Passi:** spegni la base per più di 3 cicli; fai 2 basculate; riaccendi.
- **Atteso:** dopo 3 cicli senza ACK la stazione trasmette una sola volta (`tx 1/1`); al primo ACK torna il ritentativo; la pioggia arriva; `rain_total` riparte da zero. Con la base spenta lo stato diventa `offline`.
- **Esito:** [ ] OK [ ] NO

### R-06 Portata (SYS-01)
- **Strumenti:** base nella sede definitiva, stazione alimentata dalla batteria, log base o `rssi`/`snr`.
- **Passi:** con l'antenna collegata, prova nel punto definitivo (e più lontano se vuoi); osserva 10 invii.
- **Atteso:** frame ricevuti. **Nessuna portata minima definita.** L'antenna è a circa 68 mm da un palo metallico: ripeti sul palo (`STAMPA.md`).
- **Esito:** [ ] OK [ ] NO — distanza ____ RSSI ____ SNR ____ ricevuti ____/10

---

## P. Carica solare e correnti (SEN-06)

### P-01 Segni al buio
- **Passi:** pannello coperto o scollegato; leggi due frame.
- **Atteso:** `ipan` circa 0; `iload` > 0; `ibat` < 0 (scarica), circa -`iload` (D-028).
- **Esito:** [ ] OK [ ] NO — `ipan` ____ `iload` ____ `ibat` ____

### P-02 Carica al sole
- **Passi:** S-04 e S-05 superate; collega il pannello **per ultimo**, al sole pieno, con batteria non piena.
- **Atteso:** `ipan` > 0, `ibat` > 0 (carica), `iload` > 0. Previsti fino a circa 0,7 A dal pannello e 1,2 A di carica. Un segno al contrario indica IN+ e IN- invertiti: scollega (prima il pannello) e correggi.
- **Esito:** [ ] OK [ ] NO — `ipan` ____ `iload` ____ `ibat` ____

---

## C. Consumi (SYS-04)

### C-01 Corrente di riposo
- **Scopo:** misurare tutto ciò che la batteria alimenta a stazione addormentata.
- **Strumenti:** tester con portata µA (risoluzione almeno 1 µA), due cavetti a coccodrillo, un filo per il ponte.
- **Preparazione:** assetto **Campo**, `interval_s = 600`, **pannello scollegato**, tutti i sensori collegati, INA3221 montato, pluviometro fermo, base accesa. Annota la portata massima e il fusibile dell'ingresso µA/mA del tuo tester.
- **Passi:**
  1. Estrai il fusibile della batteria.
  2. Metti il tester **in serie sul filo +**, fra portafusibile e J24, già in portata **µA**. **Il fusibile da 3 A resta al suo posto.**
  3. **Prima di dare tensione**, metti un filo di ponte fra i due puntali del tester. ⚠️ Il ponte sta **solo fra i due capi del tester**, mai fra + e - della batteria. Controlla due volte.
  4. Inserisci il fusibile. La stazione si avvia e la corrente passa dal ponte.
  5. Aspetta che la base riceva il frame, poi ancora qualche secondo.
  6. Togli il ponte, senza cambiare portata.
  7. Attendi che la lettura si stabilizzi e annota. Hai meno di 10 minuti.
  8. **Rimetti il ponte prima del ciclo successivo** (picchi fino a circa 0,16 A). Se te ne dimentichi la scheda si riavvia per la caduta sul tester, o salta il fusibile dell'ingresso µA: la misura va rifatta.
- **Atteso:** **<= 80 µA** (spec 01). Calcolato: **44 µA** (`tools/energy_budget.py`, caso nominale, include circa 3 µA della protezione di cella che sta dentro la cella e qui non si misura). `hardware/README.md` riporta invece 22 µA tipici e 55 µA peggiori.
- **Esito:** [ ] OK [ ] NO — I = ______ µA

### C-02 Riposo con reed dell'anemometro chiuso
- **Passi:** con fusibile estratto, ferma il rotore con il magnete sul reed (verifica prima la chiusura col tester: D4 lato K verso GND, scheda non alimentata). Ripeti C-01.
- **Atteso:** con la configurazione di default (R10 assente) uguale a C-01: in sonno il pull-up è spento (D-020). Solo con R10 montata e JP4 su 3V3 fisso: circa 33 µA in più. Limite 80 µA.
- **Esito:** [ ] OK [ ] NO — I = ______ µA

### C-03 Riposo dopo un intervento del watchdog
- **Scopo:** dopo un reset da guasto la radio deve essere in sleep e 3V3_SW spenta (spec 02). Con la radio in standby si avrebbero circa 1,6 mA.
- **Situazione:** **oggi non esiste un modo sicuro e documentato per provocare il watchdog.** Non fare corti sul bus e non staccare moduli sotto tensione. Serve un firmware di prova (da chiedere) oppure si misura se capita.
- **Passi (se capita):** riconoscilo dal log `station` (riga `reset N` diversa dal solito, eventuale `cycle deadline missed`) o da un buco di dati; misura come C-01 e controlla 3V3_SW.
- **Atteso:** <= 80 µA, 3V3_SW circa 0 V. Il sonno è di 2, 4 o 8 periodi, al massimo 1 h.
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUIBILE — I = ______ µA

### C-04 Energia per ciclo (facoltativa)
- **Situazione:** un tester non la misura. Servono oscilloscopio con shunt o analizzatore di potenza.
- **Atteso:** <= 90 mAs (spec 01); calcolato 66,6 mAs.
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUITA — ______ mAs

### C-05 Autonomia (SYS-04)
- **Scopo:** >= 12 mesi a sola batteria, invio ogni 10 minuti.
- **Passi:** con I di C-01 in µA calcola:
  - `mAh/giorno = I x 0,024 + 2,706` (2,706 = cicli e pioggia calcolati, non misurati)
  - aggiungi l'autoscarica: `3000 x percentuale mensile / 100 / 30,44`
  - `mesi = 2400 / mAh/giorno / 30,44`
- **Atteso:** >= 12 mesi; limite di progetto 5,5 mAh/giorno. Calcolato: 20,9 mesi senza autoscarica, 13,7 con 2%/mese, **9,1 con 5%/mese** (cella + protezione, valore generico: **non soddisfa**). Serve il datasheet della cella reale.
- **Controllo sul campo (facoltativo):** pannello scollegato per alcune settimane, annota `vbat` ogni giorno. È un'indicazione, non una prova dei 12 mesi.
- **Esito:** [ ] OK [ ] NO — mesi stimati ______

---

## B. Batteria

### B-01 Batteria scarica
- **Scopo:** sotto 3,3 V niente trasmissione, sonno di 1 h.
- **Metodo sicuro:** un **alimentatore al posto della batteria**. Non scaricare la cella. **Senza alimentatore regolabile non eseguire la prova.**
- **Strumenti:** alimentatore a uscita flottante con limite di corrente (sopra i circa 0,16 A di picco della scheda), tester.
- **Passi:**
  1. Scollega pannello, poi **estrai il fusibile e scollega la batteria**. Mai insieme all'alimentatore.
  2. Regola l'alimentatore a 3,9 V, controlla la polarità col tester, collegalo a J24.
  3. Assetto Banco-log con JP1 chiuso, J5 tolto. Verifica un invio.
  4. Porta a **3,2 V**; premi il reset della DevKit. Non scendere oltre, non superare mai 4,2 V.
  5. Riporta a 3,9 V e premi il reset.
- **Atteso:** a 3,2 V `low battery: no transmission, sleeping 1 h` e nessun frame; a 3,9 V riprende (spec 02).
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUITA

### B-02 Riavvio dopo cambio batteria
- **Passi:** 1) scollega il pannello; 2) estrai il fusibile; 3) attendi che 3V3 scenda a circa 0 V (misurala); 4) cambia la cella, controlla la polarità; 5) inserisci il fusibile; 6) pannello per ultimo.
- **Atteso:** frame entro il primo ciclo, con `seq` = 1; `id` e tarature invariati; la base accetta il frame e non aggiunge pioggia fasulla a `rain_total` (spec 03). La pioggia non ancora confermata si perde.
- **Esito:** [ ] OK [ ] NO

---

## M. Meccanica e sistema

Disegno: `cad/` (vedi `cad/STAMPA.md`). Nessun grado IP è dichiarato: i metodi qui sotto sono proposti.

### M-01 Tenuta all'acqua (PRD-04, spec 05)
- **Scopo:** nessuna infiltrazione nel contenitore della base.
- **Strumenti:** contenitore chiuso **senza elettronica né batteria**, con cordino, 6 viti serrate, passacavi con 6 cavi (anche spezzoni), antenna o tappo SMA, sfiato e rete dello scolo montati; carta assorbente dentro, anche lungo i bordi alto e basso; spruzzatore.
- **Passi:** 1) montalo verticale, col tetto e senza; 2) spruzza 3 minuti per lato (fronte, fianchi, sopra, dal basso in obliquo di 45°), senza getto in pressione né immersione; 3) asciuga l'esterno, apri e controlla la carta; 4) versa un cucchiaio d'acqua sul fondo interno e verifica che esca dallo scolo; 5) ricontrolla dopo la prima pioggia vera e dopo un mese.
- **Atteso:** carta asciutta ovunque; impronta del cordino continua, anche al centro dei bordi alto e basso; l'acqua del passo 4 esce in pochi minuti. Se il centro dei bordi è bagnato o il cordino non è segnato: cordino più morbido o di diametro maggiore, poi ripeti.
- **Esito:** [ ] OK [ ] NO — punti bagnati ______

### M-02 Montaggio su palo (SYS-06)
- **Passi:** 1) controlla che gli 8 dadi M5 delle staffe siano nelle sedi; 2) monta contenitore, mensola, tetto, pannello e sensori sul palo scelto; 3) serra in modo alternato finché il palo è stretto; 4) scuoti a mano ogni parte; 5) misura la distanza fra tetto e coperchio; 6) ricontrolla e riserra dopo il primo vento forte e dopo qualche settimana.
- **Atteso:** nessuna rotazione né scorrimento; fessura fra sella e cavallotto non chiusa a zero (altrimenti il palo è più piccolo del previsto); diametro da `parametri.yaml` (default 40 mm); fra tetto e coperchio almeno 15 mm; il tetto non tocca il contenitore. Resistenza al vento non calcolata.
- **Esito:** [ ] OK [ ] NO — diametro palo ______ mm

### M-03 Parti stampate (PRD-04)
- **Passi:** controlla materiale e incastri secondo `STAMPA.md`; la banderuola e il rotore girano liberi.
- **Atteso:** ASA/PETG, nessuna interferenza.
- **Esito:** [ ] OK [ ] NO

### M-04 Scheda da JLCPCB (PRD-03)
- **Passi:** completa `PRIMA-DI-ORDINARE.md`, ordina tu; alla consegna conta i fori e controlla le dimensioni.
- **Atteso:** solo circuito nudo, 100 x 121 mm, 2 strati.
- **Esito:** [ ] OK [ ] NO

### M-05 Sistema completo (SYS-01, SYS-02)
- **Passi:** stazione in assetto Campo sul palo, batteria e pannello, base accesa, per 24 h.
- **Atteso:** un frame ogni 600 s (circa 144 al giorno) con tutti i campi in Home Assistant.
- **Esito:** [ ] OK [ ] NO — frame mancanti ______

---

## Riepilogo per requisito

| Requisito (verifica U) | Prove | Esito |
|------------------------|-------|-------|
| SYS-01 stazione ESP32-C6 + SX1276 a batteria | S-06, V-01..03, R-01, R-06, M-05 | |
| SYS-02 base LoRa → MQTT + discovery | R-01..05, M-05 | |
| SYS-04 autonomia >= 12 mesi | C-01..C-05 | |
| SYS-06 montaggio su palo | M-02 | |
| PRD-03 circuito nudo, ordine dell'utente | M-04 | |
| PRD-04 parti stampate | M-01, M-03 | |

| Sensore | Prove |
|---------|-------|
| SEN-01 BME280 | N-02 |
| SEN-02 AS5600 | N-03 |
| SEN-03 anemometro | N-04 |
| SEN-04 pluviometro | N-05, N-06 |
| SEN-05 terreno | N-07 |
| SEN-06 INA3221 | N-08, P-01, P-02 |

Collaudatore: ____________ Data: ____________
