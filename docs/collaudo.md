# Procedura di collaudo

> **Nulla è stato provato su hardware.** I "valori attesi" sono di progetto, calcolati o simulati, non misurati.
> Scheda revisione 3.0 (disegnata, in verifica). Si intende la scheda vista dal lato componenti, con le **prese RJ in basso**.
> **Punti di misura:** TP1 VBAT (al centro, sopra la DevKit a sinistra); TP2 3V3 (accanto a JP1); TP3 3V3_SW (bordo destro, in basso); TP4 GND (a sinistra, a metà);
> TP5 POW (in alto, fra J26 e J20); TP6 BAT_N (angolo alto sinistro); TP7 P_N (sotto JP8); TP8 VPV (in alto a destra, accanto a C18).
> **R50** (POW-GND, sopra la DevKit) e **R51** (VBAT-GND, a sinistra di U2) sono piazzole vuote per la 1 k di prova: **dopo la prova resta vuoto**.
> Solo tu puoi dichiarare un requisito `validato-hardware`.

Montaggio: [`manuale-montaggio.md`](manuale-montaggio.md). Cablaggio: [`cablaggio-alimentazione.md`](cablaggio-alimentazione.md).

> ⚠️ **Regole**
> - Prove **in ordine**. Le prove S vengono prima di tutto: se una fallisce, fermati.
> - **Mai provocare un guasto**: niente inversioni, corti, cella scaricata a fondo o caricata al freddo.
> - Antenna sempre collegata quando la radio è alimentata.
> - Mai due alimentatori insieme, mai alimentatore e batteria insieme su J10.
> - Tester in corrente **solo in serie**.
> - Scollegare: prima il pannello, poi la batteria.

**Due assetti**

| Nome | Impostazione | Serve per |
|------|--------------|-----------|
| Banco-log | firmware `station`, USB sulla porta UART. Con batteria: JP1 chiuso, J5 tolto, **USB sempre collegata**. Senza batteria: JP1 aperto, J5 montato | leggere il log |
| Campo | `station-release`, JP1 chiuso, J5 tolto, USB scollegata | consumi e uso reale |

⛔ Mai JP1 chiuso + J5 montato + USB.

Ciclo subito: **reset della DevKit**, non SW1. Puoi ridurre `interval_s` (effettivo non sotto 80 s); **rimettilo a 600** prima delle prove C.

---

## S. Sicurezza elettrica (senza batteria fino a S-09)

### S-01 Controllo visivo
- **Passi:** con la lente: ponti su U3, U4, U5, U6 e sui SOT-23; pin 1 di U3, U4, U5; fasce di D6, D7, D11; polarità di C1, C4, C7, C17, C18, C22 e dei LED; non montati R10, R33, R49, R50, R51, C26, C30, C31, J28 (con la SMA: J28 e R49 montati, R48 no).
- **Atteso:** tutto conforme (manuale fase 1).
- **Esito:** [ ] OK [ ] NO — note: ________

### S-02 Corti
- **Passi:** manuale fase 2.1. La continuità fra "-" di J10 e GND si misura con POW a 0 V.
- **Atteso:** nessun corto; J10 "-" senza continuità col GND; ANA collegato a J27.
- **Esito:** [ ] OK [ ] NO

### S-03 Regolatore e protezione della cella
- **Strumenti:** alimentatore su J10 con limite 50-100 mA, resistenza 1 k appoggiata su R51, antenna collegata, tester.
- **Passi:** manuale fase 2.2: misura 3V3 su TP2, la protezione fra TP6 e TP7. Alla fine togli la 1 k.
- **Atteso:** 3V3 3,23-3,37 V; 3V3_SW circa 0; scarica eccessiva fra 2,3 e 2,5 V (più 0,02-0,04), ripresa fra 2,9 e 3,1 V col DW01A H&M (se non riprende: JP8 chiuso per un istante, con alimentatore limitato); carica eccessiva fra 4,27 e 4,39 V, ripresa circa 4,1 V o prima, con il carico.
- **Esito:** [ ] OK [ ] NO — 3V3 ____ stacco ____ ripresa ____ carica ____

### S-04 Caricatore e blocco del freddo
- **Strumenti:** alimentatore su J19 con limite 200-300 mA, resistenza 1 k appoggiata su R50, antenna collegata, tester.
- **Passi:** manuale fase 2.3: POW su TP5, ingresso del caricatore su TP8. Alla fine togli la 1 k.
- **Atteso:** POW fra circa 4,0 e 4,2 V (max 4,6); con NTC staccata POW circa 0; col ghiaccio blocco a circa 1,6 °C (0,3-2,9), ripresa a circa 3,7 °C (2,5-5,0). Acqua e ghiaccio: mescola e aspetta. Un mancato blocco, da solo, non prova un guasto (tolleranza minima 0,3 °C).
- **Esito:** [ ] OK [ ] NO — POW ____

### S-05 Modulo INA3221
- **Passi:** modulo scollegato: POW-CH1, POW-CH2, POW-CH3 (togli la resistenza dei puntali).
- **Atteso:** circa 0,1 Ω ciascuno; shunt R100.
- **Esito:** [ ] OK [ ] NO — ____ / ____ / ____

### S-06 NTC
- **Passi:** misura la NTC a temperatura ambiente, scollegata.
- **Atteso:** circa 10 k a 25 °C.
- **Esito:** [ ] OK [ ] NO — R ____ a ____ °C

### S-07 Polarità, fusibile, cella
- **Passi:** fusibile 2 A sul filo + vicino alla cella; misura il cavo sul connettore volante: + verso il pin 1 di J10; NTC a contatto con la cella.
- **Atteso:** segni corretti.
- **Esito:** [ ] OK [ ] NO

### S-08 Tensione a vuoto del pannello
- **Passi:** pannello scollegato, al sole: misura segno e valore.
- **Atteso:** **mai oltre 28 V**, anche col freddo; per il pannello da 6 V stimati circa 7,5 V, fino a 8,6 V. R22 adatta al pannello.
- **Esito:** [ ] OK [ ] NO — V = ______

### S-09 Negativi separati, a cablaggio fatto
- **Passi:** tutto cablato, **fusibile estratto, pannello staccato**: con **POW (TP5) a 0 V** (misuralo prima), continuità fra TP6 (il "-" di J10) e TP4. Nessun filo sui pin GND accanto ai canali dell'INA3221.
- **Atteso:** nessuna continuità.
- **Esito:** [ ] OK [ ] NO

---

## V. Tensioni a stazione montata

### V-01 VBAT
- **Passi:** pannello scollegato; misura la batteria fra la vite CH2 di J20 (+ della batteria) e TP6, poi TP1 verso TP4.
- **Atteso:** quasi uguali a riposo; cella fra 3,3 e 4,2 V.
- **Esito:** [ ] OK [ ] NO — batteria ____ VBAT ____

### V-02 3V3
- **Passi:** assetto Campo, a riposo e durante un ciclo.
- **Atteso:** 3,23-3,37 V; mai sotto 3,0 V.
- **Esito:** [ ] OK [ ] NO — ______ V

### V-03 3V3_SW
- **Passi:** (facoltativo `wind_window_ms = 10000`, poi 3000). Guarda a riposo, poi premi reset.
- **Atteso:** circa 0 V a riposo; per qualche secondo circa 3,3 V.
- **Esito:** [ ] OK [ ] NO — spenta ____ accesa ____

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
- **Passi:** confronta `vbat` (letto sul canale CH2) con il tester su J10.
- **Atteso:** circa uguali (risoluzione INA 8 mV; tolleranza non definita). `soc` è una stima.
- **Esito:** [ ] OK [ ] NO — `vbat` ____ tester ____

### N-09 Sensore assente
- **Scopo:** un sensore mancante non blocca il ciclo.
- **Passi:** **scollega il pannello e togli il fusibile**, sfila la presa di un sensore I2C o della sonda, rimetti il fusibile. Alla fine ripristina allo stesso modo.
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
- **Atteso:** frame ricevuti. **Nessuna portata minima definita.** Ripeti con la stazione sul palo: la posizione dell'antenna va rivista col nuovo contenitore.
- **Esito:** [ ] OK [ ] NO — distanza ____ RSSI ____ SNR ____ ricevuti ____/10

---

## P. Carica solare e correnti (SEN-06)

### P-01 Segni al buio
- **Passi:** pannello coperto o scollegato; leggi due frame.
- **Atteso:** `ipan` circa 0; `iload` > 0; `ibat` < 0, circa -`iload`; `vp` fra 0 e 0,4 V (errore dell'ADC).
- **Esito:** [ ] OK [ ] NO — `ipan` ____ `iload` ____ `ibat` ____ `vp` ____

### P-02 Carica al sole
- **Passi:** S-01 ... S-09 superate; pannello **per ultimo**, sole pieno, batteria non piena, cella fra circa 5 e 55 °C.
- **Atteso:** `ibat` > 0; `ipan` > 0 e circa uguale a `ibat` + `iload`; corrente di carica al massimo circa 0,8 A (0,73-0,88), meno con poco sole; D12 rosso acceso; `vp` circa 5,5 V (5,34-5,75) mentre il caricatore lavora al punto di lavoro.
- **Segni invertiti:** fili CHx scambiati. Scollega (prima il pannello) e correggi.
- **Esito:** [ ] OK [ ] NO — `ipan` ____ `iload` ____ `ibat` ____ `vp` ____

### P-03 Tensione del pannello (`vp`)
- **Passi:** confronta `vp` col tester su J19.
- **Atteso:** entro circa ±1,8% più 0,37 V. Con la carica bloccata dal freddo si legge circa 0,6 V in meno.
- **Esito:** [ ] OK [ ] NO — `vp` ____ tester ____

### P-04 Fine carica
- **Passi:** con sole, aspetta la batteria piena.
- **Atteso:** D13 verde acceso, `vbat` circa 4,2 V.
- **Esito:** [ ] OK [ ] NO

---

## C. Consumi (SYS-04)

### C-01 Corrente di riposo
- **Strumenti:** tester con portata µA (risoluzione 1 µA), cavetti, un filo per il ponte.
- **Preparazione:** assetto **Campo**, `interval_s = 600`, **pannello scollegato**, sensori e INA3221 collegati, pluviometro fermo, base accesa. Annota portata massima e fusibile dell'ingresso µA.
- **Passi:**
  1. Estrai il fusibile della batteria.
  2. Metti il tester in portata **µA in serie sul filo +**, fra portafusibile e J10. **Il fusibile da 2 A resta al suo posto.**
  3. **Prima di dare tensione**, ponte fra i due puntali. ⚠️ Solo fra i due capi del tester, mai fra + e - della batteria.
  4. Inserisci il fusibile.
  5. Aspetta che la base riceva il frame, poi qualche secondo.
  6. Togli il ponte senza cambiare portata.
  7. Leggi quando è stabile. Hai meno di 10 minuti.
  8. **Rimetti il ponte prima del ciclo successivo.** Altrimenti la scheda si riavvia o salta il fusibile del tester.
- **Atteso:** **<= 80 µA** (spec 01). Calcolato: **30 µA tipici, 60 peggiori** (`hardware/README.md`).
- **Esito:** [ ] OK [ ] NO — I = ______ µA

### C-02 Riposo con reed dell'anemometro chiuso
- **Passi:** fusibile estratto, ferma il rotore col magnete sul reed (verifica: il piedino destro di D2 verso TP4 suona, con JP3 montato). Ripeti C-01.
- **Atteso:** con R10 assente uguale a C-01. Solo con R10 su 3V3 fisso: circa 33 µA in più.
- **Esito:** [ ] OK [ ] NO — I = ______ µA

### C-03 Riposo dopo un intervento del watchdog
- **Situazione:** **non esiste un modo sicuro per provocarlo.** Serve un firmware di prova, oppure si misura se capita.
- **Passi (se capita):** log `station` (`cycle deadline missed` o riga `reset N` diversa dal solito) o buco di dati; misura come C-01.
- **Atteso:** <= 80 µA, 3V3_SW circa 0 V (radio in standby = circa 1,6 mA).
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUIBILE — I = ______ µA

### C-04 Energia per ciclo (facoltativa)
- **Strumenti:** oscilloscopio con shunt o analizzatore di potenza.
- **Atteso:** <= 90 mAs; calcolato 67,2 mAs.
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUITA — ______ mAs

### C-05 Autonomia (SYS-04)
- **Passi:** con I di C-01 in µA:
  - `mAh/giorno = I x 0,024 + 2,730` (cicli e pioggia calcolati)
  - aggiungi l'autoscarica: `3000 x percentuale mensile / 100 / 30,44`
  - `mesi = 2400 / mAh/giorno / 30,44`
- **Atteso:** >= 12 mesi; limite di progetto 5,5 mAh/giorno. Calcolato: 20,8 mesi senza autoscarica, 13,7 con 2%/mese, **9,0 con 5%/mese** (cella + protezione, valore generico: **non soddisfa**). Serve il datasheet della cella.
- **Esito:** [ ] OK [ ] NO — mesi stimati ______

---

## B. Batteria

### B-01 Batteria scarica (firmware)
- **Metodo sicuro:** alimentatore **al posto della batteria**. Non scaricare la cella. Senza alimentatore non eseguire.
- **Passi:**
  1. Scollega il pannello, estrai il fusibile, scollega la batteria.
  2. Alimentatore a 3,9 V, limite sopra 0,16 A, su J10 col cavo controllato al tester. INA3221 collegato, antenna collegata.
  3. Assetto Banco-log con JP1 chiuso, J5 tolto. Verifica un invio.
  4. Porta a **3,2 V**, premi reset. Non scendere oltre.
  5. Torna a 3,9 V, premi reset.
- **Atteso:** a 3,2 V `low battery: no transmission, sleeping 1 h`; a 3,9 V riprende.
- **Esito:** [ ] OK [ ] NO [ ] NON ESEGUITA

### B-02 Riavvio dopo cambio batteria
- **Passi:** pannello staccato; fusibile estratto; attendi 3V3 circa 0; cambia cella, controlla polarità, rimetti la NTC sulla cella; fusibile; pannello per ultimo.
- **Atteso:** frame al primo ciclo con `seq` = 1; `id` e tarature invariati; nessuna pioggia fasulla in `rain_total`. La pioggia non confermata si perde.
- **Esito:** [ ] OK [ ] NO

---

## M. Meccanica e sistema

> ⚠️ **La parte sul contenitore andrà aggiornata**: va rifatto sulla nuova scheda (D-046).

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
- **Atteso:** solo circuito nudo, 2 strati, 100 x 121 mm.
- **Esito:** [ ] OK [ ] NO

### M-05 Sistema completo (SYS-01, SYS-02)
- **Passi:** stazione in assetto Campo sul palo, batteria e pannello, base accesa, per 24 h.
- **Atteso:** un frame ogni 600 s (circa 144 al giorno) con tutti i campi in Home Assistant.
- **Esito:** [ ] OK [ ] NO — frame mancanti ______

---

## Riepilogo per requisito

| Requisito (verifica U) | Prove | Esito |
|------------------------|-------|-------|
| SYS-01 stazione ESP32-C6 + SX1276 a batteria | S-01..S-09, V-01..03, R-01, R-06, M-05 | |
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
| SEN-06 INA3221 | S-05, N-08, P-01..P-04 |

Collaudatore: ____________ Data: ____________
