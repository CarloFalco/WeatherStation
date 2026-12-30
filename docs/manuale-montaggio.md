# Manuale di montaggio: stazione meteo e ricevitore base

> **Nulla è stato provato su hardware.** Scheda, firmware e parti stampate sono `progettato` o `verificato-software`.
> Scheda revisione 3.0 (100 x 121 mm): **disegnata, in verifica**. Figura: `hardware/fab/weatherstation_3d_top.png`.
> **Non ordinare** la scheda finché [`PRIMA-DI-ORDINARE.md`](PRIMA-DI-ORDINARE.md) lo vieta.
> Il collaudo è in [`collaudo.md`](collaudo.md). Se qualcosa non torna, fermati e annotalo.

## ⚠️ Pericoli: leggi prima di tutto

> **BATTERIA.** Una batteria Li-ion in corto o maltrattata può incendiarsi.
> - **Fusibile da 2 A OBBLIGATORIO** sul filo + della batteria, vicino alla cella.
> - Batteria **solo su J10**. Misura la polarità del cavo prima di inserirlo.
> - Non lasciare una batteria invertita: si scarica a circa 2 mA.
> - **JP9 chiuso toglie il blocco del freddo.** Lascialo aperto.
>
> **PANNELLO.** Tensione a vuoto **mai oltre 28 V**, nemmeno col gelo.
>
> **ANTENNA.** **Mai dare tensione senza antenna collegata.**
>
> **ORDINE.** Fili (fusibile estratto, pannello staccato) → controlli col tester → batteria → **pannello per ultimo**. Per scollegare: prima il pannello.
>
> **USB.** **VIETATO** avere insieme JP1 chiuso, J5 montato e USB collegata (fase 5).
>
> **NEGATIVI.** Il "-" di J10 **non** è il GND della scheda. Non unirli mai. (Il "-" del pannello invece è il GND.)

## Mappa della scheda

Si intende la scheda vista dal lato componenti, con le **prese RJ in basso**.

| Dove | Che cosa c'è |
|------|--------------|
| Bordo alto, da sinistra | J10 batteria, J26 NTC, J20 (POW, CH1, CH2, CH3), L1, D6 e D7, J19 pannello |
| In alto a sinistra | protezione cella (U4, Q7, Q8), JP8; più sotto blocco gelo (U5), JP9 |
| Sotto J20 | JP5, JP6, JP7, C22, F1 |
| In alto a destra | caricatore (U3, C18, R22), LED D12 "CARICA" e D13 "PIENA" |
| Bordo sinistro | J27 (U.FL), sotto J28 (SMA, non montata) |
| A sinistra, in basso | radio U6, C4 |
| A destra, al centro | DevKit, con le prese USB sul bordo destro |
| Sotto la DevKit | JP1, J18, SW1, JP4 |
| Fascia in basso | BAV99 D1-D5, JP2, JP3 |
| Bordo basso, da sinistra | J11 BME280, J12 INA3221, J13 AS5600, J14 TERRENO, J15 PIOGGIA, J16 ANEMOM. |

| Punto di misura | Rete | Dove |
|-----------------|------|------|
| TP1 | VBAT | al centro, sopra il lato sinistro della DevKit |
| TP2 | 3V3 | accanto a JP1, alla sua destra |
| TP3 | 3V3_SW | bordo destro, in basso, accanto a C10 |
| TP4 | GND | a sinistra, a metà altezza, sopra la scritta di JP1 |
| TP5 | POW | in alto, fra J26 e J20 |
| TP6 | BAT_N | angolo alto sinistro, sotto J10 |
| TP7 | P_N | a sinistra, sotto JP8 |
| TP8 | VPV | in alto a destra, accanto a C18 |

**Piazzole di prova, da lasciare vuote:** **R50** (1 k, POW-GND), coricata sopra il lato sinistro della DevKit; **R51** (1 k, VBAT-GND), in piedi a sinistra di U2.

**Pezzi che NON si montano:** R10, R33, C26, C30, C31, R50, R51, e con l'antenna U.FL anche J28 e R49.
Se usi la SMA: monta J28 e R49, e **non** montare R48 (J27 resta inutilizzato).

## Ordine delle fasi

| Fase | Cosa | Batteria collegata |
|------|------|--------------------|
| 0 | Materiale e controlli | no |
| 1 | Saldatura: prima SMD, poi fori passanti | no |
| 2 | Prove col tester, caricatore e protezioni con alimentatore | **no** |
| 3 | Preparazione dei moduli esterni | no |
| 4 | Misura dei cavi e scelta di JP2 e JP3 | no |
| 5 | Ponticelli | no |
| 6 | Firmware della stazione (al banco, da USB) | no |
| 7 | Ricevitore base | no |
| 8 | Cablaggio e prova al banco | sì |
| 9 | Montaggio meccanico | no durante il lavoro sui fili |
| 10 | Messa in servizio e tarature | sì |

## Fase 0: materiale e attrezzi

| Cosa | Note |
|------|------|
| PCB WeatherStation v3.0 | 100 x 121 mm |
| Componenti di `hardware/fab/weatherstation_bom.csv` | non montare: R10, R33, R49, R50, R51, C26, C30, C31, J28 |
| ESP32-C6-DevKitC-1 | |
| Modulo radio HopeRF RFM95W 868 MHz (U6) | si salda sulla scheda |
| Antenna 868 MHz 50 Ω con cavetto U.FL-SMA da pannello | obbligatoria |
| Modulo INA3221 CJMCU-3221, moduli BME280 e AS5600 | INA3221 resta esterno |
| Sonda capacitiva del terreno (v1.2) | |
| Anemometro (stampato, reed GPS14A) e pluviometro a reed | |
| Pannello 6 V, circa 4 W | `da_confermare`; decide R22 |
| Cella 18650 (3000 mAh previsti) + portabatteria | `da_confermare`; meglio protetta |
| Fusibile 2 A con portafusibile in linea | obbligatorio |
| NTC 10 kΩ B 3977 con connettore JST PH | sonda della cella |
| Cavo batteria JST XH, AWG 22 | |
| Cavi RJ a 6 posizioni, fili almeno 0,5 mm², puntalini | |
| Ricevitore: seconda DevKit + modulo radio SX1276 868 MHz + antenna | |

Minuteria e parti meccaniche: [`../cad/STAMPA.md`](../cad/STAMPA.md) (da aggiornare).

**Attrezzi:** saldatore a punta fine, stagno sottile, flussante, treccia dissaldante, pinzette, lente, tronchesi, tester (continuità, diodi, volt, ohm, µA, mA), calibro, cacciaviti, crimpatrice (JST, RJ, puntalini), PC con PlatformIO, cavo USB.
**Alimentatore da banco** regolabile, con limite di corrente e uscita flottante, e **una resistenza da 1 k (1/4 W)** con due cavetti: servono per le prove della fase 2.

## Fase 1: saldatura del PCB

Segui sempre la serigrafia e la mappa qui sopra. I valori degli SMD non sono scritti sulla scheda: usa le tabelle o la BOM.

### 1.1 SMD a mano: prima di tutto

Saldali a scheda ancora vuota. Metodo: stagna una piazzola, appoggia il pezzo, fissa quel piedino, controlla l'allineamento, salda gli altri. Togli i ponti con flussante e treccia.

> ⚠️ **Molti SOT-23 sono identici a vista** (transistor e diodi diversi). Apri **una sola busta alla volta** e saldali tutti prima di passare alla successiva.

| N. | Pezzi | Dove | Orientamento e note |
|----|-------|------|---------------------|
| 1 | U3 (CN3791, SSOP-10) | in alto a destra | pin 1 **in alto a destra** (segno in serigrafia) |
| 2 | U4 (DW01A, SOT-23-6) | in alto a sinistra | entra anche girato: pin 1 **in alto a sinistra** |
| 3 | U5 (LM2903B, SOIC-8) | a sinistra, sotto U4 | pin 1 **in alto a sinistra** |
| 4 | D1-D5 (BAV99) | fascia in basso, vicino alle prese RJ | entra in un solo verso |
| 5 | D9, D10, D14 (BAT54); D8 (BZX84C10) | D9, D10, D14 in alto a sinistra; D8 sotto i morsetti del pannello | come sopra |
| 6 | Q1, Q7, Q8 (AO3400A) | in alto a sinistra | come sopra |
| 7 | Q4, Q5, Q10 (AO3401A) | in alto a destra, vicino a J19 | come sopra |
| 8 | Q6 (MMBT3906); Q9, Q11 (MMBT3904) | a sinistra, protezione e blocco gelo | come sopra |
| 9 | Resistenze e condensatori 0805 (tabella) | tre zone: sinistra, caricatore, sotto la DevKit (C25, R27, R28) | nessun verso. I ceramici non hanno scritte: non mescolarli |
| 10 | R1 (0R15, 1206), C19 (10 µF 50 V), C23 (10 µF 25 V) | R1 e C23 accanto a L1; C19 a destra di D7 | non scambiare C19 e C23. R33 non si monta |
| 11 | D6, D7 (STPS2H100A) | bordo alto, a destra di L1 | **fascia (K) a sinistra** |
| 12 | U6 (radio RFM95W) | a sinistra, in basso | vedi 1.2 |
| 13 | J27 (U.FL) | bordo sinistro | salda prima il segnale, poi le masse, senza insistere |
| 14 | L1 (47 µH) | in alto, al centro | nessun verso. Serve molto calore |

**SMD 0805**

| Valore | Sigle |
|--------|-------|
| 0 Ω | R47, R48 (**R49 non si monta**: si monta solo per la SMA, al posto di R48) |
| 10 Ω (1206) | R33: non montare |
| 120 Ω | R24 |
| 1 k | R32 |
| 2k2 | R31 |
| 4k7 | R36 |
| 7k5 | R43 |
| 8k2 | R40 |
| 9k1 | R39 |
| 10 k | R23, R35 |
| 12 k | R28 |
| 22 k | R37 |
| 33 k | R38 |
| 47 k | R34 |
| 68 k | R41 |
| 100 k | R26, R27, R42, R45, R46 |
| 2M2 | R29, R30, R44 |
| 100 nF | C20, C24, C25, C27, C28, C29 |
| 220 nF | C21 |
| non montare | C26 (1 nF), C30, C31 |

### 1.2 Modulo radio RFM95W (U6)

1. Lato componenti **in alto**. Le scritte dei pin sono **sul retro**: prima di appoggiarlo, segna l'angolo del pin 1 (GND) e di "ANA".
2. Sulla scheda il pin 1 (segno a triangolo) è **in basso a destra**, "ANA" (pin 9) **in alto a sinistra**, verso J27.
3. Salda un angolo, allinea, salda l'angolo opposto, poi tutte le **16** piazzole, masse comprese.
4. Controlla con la lente: nessun ponte fra piazzole vicine (passo 2 mm).

### 1.3 Componenti a foro passante

Dal più basso al più alto. Misura ogni resistenza prima di saldarla.

| N. | Componenti | Dove | Orientamento e note |
|----|------------|------|---------------------|
| 1 | Resistenze (tabella sotto) | sotto la DevKit; R22 e R25 in alto a destra | **R10, R50, R51 restano vuote** |
| 2 | D11 (SA5.0A) | sotto la DevKit, a destra | fascia (K) **in alto** |
| 3 | Ceramici: C2, C3 (1 µF); C10 (**10 nF**); C5, C6, C8, C9, C11-C16 (100 nF) | centro e basso | nessun verso |
| 4 | Ponticelli JP1-JP9, J18 | vedi mappa | |
| 5 | SW1; D12 (rosso), D13 (verde) | SW1 bordo destro; LED in alto a destra | LED: gamba corta (catodo) **a sinistra**, nella piazzola quadrata |
| 6 | J10 (XH), J26 (PH) | bordo alto, a sinistra | verso come in serigrafia: su J10 il **+ è a destra** |
| 7 | U2 | al centro, a sinistra della DevKit | lato piatto **verso le prese RJ** |
| 8 | Q2, Q3 (TO-92) | sotto la DevKit | lato piatto **verso le prese RJ** |
| 9 | Strip femmina 2 x 16 per la DevKit | a destra, al centro | infilale sulla DevKit per allinearle, poi toglila |
| 10 | C1, C17, C7 (10 µF) | centro | **+ in alto** per C1 e C17, **a sinistra** per C7 |
| 11 | C4 (220 µF) | in basso a sinistra | **+ a sinistra** |
| 12 | C18 (100 µF 35 V) | in alto a destra | **+ a destra** |
| 13 | C22 (47 µF) | sotto J20 | **+ a sinistra** |
| 14 | Morsetti J19 (2 poli), J20 (4 poli) | bordo alto | imbocco dei fili verso l'esterno |
| 15 | Prese RJ J11-J16 | bordo basso | a filo del bordo |
| 16 | F1 | sotto JP5-JP7 | nessun verso |
| 17 | J28 (SMA) | bordo sinistro | **solo** se usi la SMA, con R49 |

| Valore | Sigle |
|--------|-------|
| 100 Ω | R14, R16 |
| 1 k | R9, R11, R17 |
| 2k2 | R25 |
| 4k7 | R4, R13, R15 |
| 10 k | R2, R5 |
| 36 k | R22 (per il pannello da 6 V) |
| 47 k | R8, R12 |
| 100 k | R3, R18, R19, R20 |
| 1 M | R21 |

| TO-92 (lato piatto di fronte, da sinistra) | 1 | 2 | 3 |
|------|---|---|---|
| Q2 2N3904 o PN2222A | E | B | C |
| Q3 PN2907A | E | B | C |
| U2 MCP1700 | GND | VIN | VOUT |

- [ ] Rifila i reofori sul lato saldature.
- [ ] Lava o pulisci il flussante e ricontrolla con la lente.

## Fase 2: controlli PRIMA di collegare la batteria

> ⚠️ **Nessuna batteria in questa fase.** DevKit, moduli, cavi e pannello scollegati.

### 2.1 Corti (scheda spenta)

| Tra | Atteso |
|-----|--------|
| VBAT, 3V3, 3V3_SW, POW verso GND | nessun corto stabile (un bip breve è un condensatore) |
| J19 "+" e GND | nessun corto |
| J10 "+" e J10 "-" | nessun corto |
| J10 "-" e GND (misura con POW a 0 V) | **nessuna continuità** |
| Centro di J27 e GND | nessun corto |
| Pin 9 di U6 (ANA) e centro di J27 | continuità |

Controlla a vista, con la lente, tutti i pin di U3, U4, U5, U6.

### 2.2 Regolatore e protezione della cella (alimentatore su J10)

L'alimentatore fa la parte della cella. Prepara un cavo JST XH; **controlla la polarità col tester** prima di innestarlo.

1. Cappucci su **JP5 e JP6**. JP8 aperto. JP1 chiuso. DevKit assente. Nulla su J19.
2. **Collega l'antenna**: il modulo radio riceve i 3,3 V.
3. Appoggia una **1 k sulle piazzole R51** (VBAT-GND, in piedi a sinistra di U2): infila i reofori senza saldare e controlla col tester che fra TP1 e TP4 ci sia circa 1 k. Senza questo carico i condensatori (circa 240 µF) nascondono lo scatto per minuti.
4. Alimentatore a **3,7 V**, limite **50-100 mA**. Collega a J10.

| Punto (verso GND) | Atteso |
|-------------------|--------|
| POW, VBAT | circa 3,7 V |
| 3V3 | 3,23-3,37 V (datasheet MCP1700, ±2%) |
| 3V3_SW | circa 0 V |
| fra TP6 (BAT_N) e TP7 (P_N) | circa 0 V (protezione chiusa) |

TP4 (GND) è il riferimento. TP5 = POW, TP1 = VBAT, TP2 = 3V3, TP3 = 3V3_SW.

5. **Scarica eccessiva:** abbassa piano la tensione. Intorno a **2,3-2,5 V** (più 0,02-0,04 V) la protezione apre: la tensione fra TP6 e TP7 sale nettamente e VBAT crolla. Risali: col DW01A di H&M Semi deve riprendere intorno a **2,9-3,1 V**. Altri produttori possono richiedere il caricatore. Se non riprende, chiudi JP8 per un istante, con l'alimentatore limitato in corrente.
6. **Carica eccessiva** (facoltativa): sali piano fino a **4,4 V, mai oltre**. Intorno a 4,27-4,39 V la protezione blocca solo la carica: la scheda resta accesa e fra TP6 e TP7 compaiono pochi decimi di volt. Sotto circa 4,1 V torna a 0; con il carico collegato può riprendere anche prima.
7. Se non succede quanto scritto, **non collegare la batteria**: controlla U4, Q7, Q8, R31, R32, R36.
8. Spegni, stacca l'alimentatore e **togli la 1 k da R51**.

Non provare il corto circuito né la batteria invertita.

### 2.3 Caricatore e blocco del freddo (alimentatore su J19)

L'alimentatore fa la parte del pannello. **Togli prima l'alimentatore da J10: mai due alimentatori insieme** (e mai la batteria).

1. Cappucci su **JP5, JP6, JP7**. JP9 **aperto**. NTC collegata a J26, a temperatura ambiente.
2. Antenna collegata. Alimentatore a **7,5 V** (circa la tensione a vuoto stimata del pannello), limite **200-300 mA**. + su J19 "+".
3. POW (TP5) deve stare fra circa **4,0 e 4,2 V** (può oscillare, massimo 4,6 V): senza batteria è normale. Su TP8 (VPV) si legge la tensione che arriva al caricatore.
4. Spegni. Appoggia la **1 k sulle piazzole R50** (POW-GND, sopra la DevKit). Aspetta che POW scenda a circa 0, **stacca la NTC**, riaccendi: POW deve restare circa 0 (carica bloccata) e TP8 molto sotto i 7,5 V.
5. Facoltativo: NTC chiusa in un sacchetto, in acqua e ghiaccio: mescola e aspetta. La carica si blocca (circa 1,6 °C) e riprende scaldandola (circa 3,7 °C). La tolleranza minima è 0,3 °C: un mancato blocco, da solo, non prova un guasto.
6. Spegni, ricollega la NTC e **togli la 1 k da R50**. **Togli i cappucci** JP5, JP6, JP7 (lasciali solo se non userai l'INA3221).

I valori di corrente e i LED si controllano con la batteria vera (collaudo P-02).

## Fase 3: preparazione dei moduli esterni

| Modulo | Cosa fare |
|--------|-----------|
| BME280, AS5600, INA3221 | rimuovi il LED di alimentazione, se presente |
| AS5600 | configuralo per **3,3 V** (su alcuni moduli serve un ponticello) |
| Sonda terreno | alimentata a 3,3 V, uscita mai sopra 3,3 V. Molte "v1.2" richiedono un controllo del regolatore di bordo |
| INA3221 | **senza modifiche**. Prova POW-CHx e fili: [`cablaggio-alimentazione.md`](cablaggio-alimentazione.md) |

### Collegamento alle prese RJ

| Presa | pin 2 | pin 3 | pin 4 | pin 5 |
|-------|-------|-------|-------|-------|
| J11 BME280, J12 INA3221, J13 AS5600 | GND | SCL | SDA | 3V3_SW |
| J14 TERRENO | GND | segnale | - | 3V3_SW |
| J15 PIOGGIA, J16 ANEMOM. | GND (JP2/JP3) | GND (JP2/JP3) | contatto | - |

Pin 1 e 6 non collegati.

> ⚠️ **Le prese sono identiche.** Scambiare i cavi può danneggiare un sensore. Etichetta ogni cavo.

Non fidarti dei colori. A scheda spenta, col cavo inserito:

| Filo al modulo | Deve suonare o leggere verso |
|----------------|------------------------------|
| GND | punto GND |
| VCC | punto 3V3_SW |
| SDA | foro "6" della DevKit: circa 100 Ω |
| SCL | foro "7" della DevKit: circa 100 Ω |
| uscita sonda | foro "0" della DevKit: circa 1 k |

## Fase 4: JP2 (pioggia) e JP3 (vento)

Il contatto reed va sul **pin 4**. L'altro filo sul pin 2 (cavi v1.0) o sul pin 3 (poli centrali).

1. Scheda spenta, nessun cappuccio su JP2 e JP3.
2. Inserisci il cavo. Tieni il reed chiuso con un magnete.
3. Cerca la continuità:

| Sensore | Puntale fisso | Poi prova |
|---------|---------------|-----------|
| Pluviometro | **D1** (vicino a J15): il piedino solo, sul lato destro | pin 1 (in alto, "RJ p.2") o pin 3 (in basso, "RJ p.3") di **JP2** |
| Anemometro | **D2** (vicino a J16): il piedino solo, sul lato destro | pin 1 (in alto) o pin 3 (in basso) di **JP3** |

| Suona verso | Cappuccio |
|-------------|-----------|
| pin 1 | **1-2** |
| pin 3 | **2-3** |
| nessuno | cavo non compatibile: nessun cappuccio, ricontrolla |

JP2 e JP3 sono appena sopra le prese J14-J15 e J15-J16.

## Fase 5: ponticelli

### JP1 (sul PCB) e J5 (sulla DevKit)

| JP1 | J5 | USB | Esito |
|-----|----|-----|-------|
| chiuso | tolto | no | **uso in campo** |
| chiuso | tolto | sì | ammesso |
| aperto | montato | sì | **programmazione al banco** |
| aperto | montato | no | spento |
| aperto | tolto | - | modulo senza alimentazione: da evitare con USB |
| chiuso | montato | no | da evitare: scarica la batteria |
| chiuso | montato | sì | ⛔ **VIETATO** |

### Gli altri

| Ponticello | Dove | Posizione normale | Note |
|------------|------|-------------------|------|
| JP1 | a sinistra, sotto la DevKit | chiuso in campo | tabella sopra |
| JP2, JP3 | fascia in basso | 1-2 (in alto) oppure 2-3 | fase 4 |
| JP4 | bordo destro, sotto SW1 | aperto (R10 non montata) | 1-2 = i due pin a sinistra = 3V3 fisso; 2-3 = 3V3_SW; con R10 `anemo_pullup = external` |
| JP5, JP6 | sotto J20, una sopra l'altra: JP6 in alto, JP5 in basso | aperti | chiusi solo **senza** INA3221 |
| JP7 | a destra di JP6 | aperto | come sopra |
| JP8 | angolo alto sinistro ("NO PROT.") | aperto | chiuso solo con cella già protetta |
| JP9 | a sinistra, a metà ("NO GELO") | **aperto** | chiuso toglie il blocco del freddo |
| R48 / R49 | sotto J27 | R48 (U.FL) | R49 per la SMA: **mai tutte e due** |

> ⚠️ Non usare `anemo_pullup = external` senza R10. Non montare R10 su 3V3 fisso lasciando `internal`.

## Fase 6: firmware della stazione (lo carichi tu)

Al banco: **batteria e pannello scollegati, JP1 aperto, J5 montato**, DevKit inserita, **antenna collegata**.

1. Controlla `firmware/data/config.ini`. `id` obbligatorio: 1-12 caratteri `A-Z a-z 0-9 - _`. Punto decimale, non virgola.
2. USB sulla porta **UART** della DevKit (bordo destro, quella in basso).
3. Dalla cartella `firmware` (PlatformIO del progetto: `..\.venv\Scripts\pio.exe`):

```
pio run -e station -t upload
pio run -e station -t uploadfs
pio device monitor
```

> ⚠️ **`uploadfs` è obbligatorio.** Senza `config.ini` la stazione **non trasmette**.

4. Nel log: `config result 2` = configurazione illeggibile o errata.
5. **In campo usa `station-release`**, dopo il collaudo: `pio run -e station-release -t upload`.
6. Scollega la USB, **togli J5, chiudi JP1**.

Con J5 tolto e senza USB usa **solo** `station-release`.
Binari di una release senza compilare: [`../firmware/README.md`](../firmware/README.md).

| Tasto | Effetto |
|-------|---------|
| Reset della DevKit | riavvia, rilegge `config.ini`, fa subito un ciclo |
| **SW1** 3 s | ⚠️ **riscrive `config.ini` con i default** (perdi le tarature) |

## Fase 7: ricevitore base

DevKit + modulo radio SX1276 868 MHz, senza PCB. Scheda prevista: ESP32-C6-DevKitC-1 (`da_confermare`). J5 montato, alimentazione da USB.

| Segnale del modulo | Pin su RFM95W | DevKit |
|--------------------|---------------|--------|
| GND | 1, 8, 10 | GND |
| DIO0 | 14 | GPIO23 |
| RESET | 6 | GPIO22 |
| NSS | 5 | GPIO18 |
| SCK | 4 | GPIO21 |
| MISO | 2 | GPIO20 |
| MOSI | 3 | GPIO19 |
| 3V3 | 13 | 3V3 (mai 5V) |

Con un modulo diverso segui i nomi dei segnali, non i numeri.

1. Collega l'**antenna** prima di accendere.
2. Copia `gateway/secrets.h.example` in `gateway/secrets.h` (non versionarlo).

| Voce | Valore |
|------|--------|
| `WIFI_SSID`, `WIFI_PASSWORD` | rete a 2,4 GHz |
| `MQTT_HOST`, `MQTT_PORT` | broker Mosquitto (1883) |
| `MQTT_USER`, `MQTT_PASSWORD` | `""` se il broker è anonimo |

3. `pio run -e gateway -t upload`, poi `pio device monitor`. Atteso: `radio ready`.

### MQTT e Home Assistant

| Topic | Contenuto |
|-------|-----------|
| `meteo/gateway/status` | `online` / `offline` |
| `meteo/<id>/state` | misure, `rssi`, `snr`, `rain_total` |
| `homeassistant/sensor/<id>/<campo>/config` | discovery automatica |

- Compare il dispositivo "Stazione meteo <id>".
- Per la pioggia usa **`rain_total`** (riparte da zero al riavvio della base).
- "Corrente di carica" (`ipan`) è quella in uscita dal caricatore. "Tensione pannello" è `vp`.
- Entità non disponibili dopo 7800 s senza dati. Fino a 8 stazioni.

## Fase 8: cablaggio e prova al banco

Segui **[`cablaggio-alimentazione.md`](cablaggio-alimentazione.md)**: connettori, fili, ordine, errori.

> ⚠️ Fusibile estratto e pannello staccato mentre lavori. Polarità misurata. Antenna collegata. NTC sulla cella. **Pannello per ultimo.**

Poi esegui [`collaudo.md`](collaudo.md) **prima** di chiudere il contenitore.

## Fase 9: montaggio meccanico

> ⚠️ **Questa parte andrà aggiornata**: il contenitore va rifatto sulla nuova scheda (D-046). Morsetti, moduli, fusibile e viteria qui sotto sono quelli del progetto precedente (fusibile attuale: 2 A).

Dettagli, orientamenti di stampa, viteria completa e quote da misurare: [`../cad/STAMPA.md`](../cad/STAMPA.md). Nessun pezzo è stato ancora stampato o provato.

### 9.0 Prima di stampare
- [ ] Misure dell'elenco "Bloccano la stampa" in fondo a `STAMPA.md`, riportate in `cad/quote_cad.yaml` / `config/parametri.yaml`, poi `cad\check.py`.
- [ ] `provino_stampa`: ritiro, sede del cuscinetto, inserti, cordino.

### 9.1 Sensori del vento (STAMPA.md, "Montaggio" e "Centraggio AS5600")
| Passo | Cosa | Viteria |
|-------|------|---------|
| 1 | Inserti nel corpo, collare incollato; solo velocità: reed e fermareed | 3 inserti M3; 2 M2.5x5 |
| 2 | Cuscinetto alto, `distanziale_anelli`, cuscinetto basso | 2 608ZZ |
| 3 | **Solo direzione, prima dell'albero:** centraggio AS5600 con la dima | 2 M2.5x8 dal fondo, 3 M3x8 |
| 4 | Albero con mozzo, rondelle, dadi; magnete nel portamagnete | barra M8, dadi M8, rondella EPDM, dado cieco |
| 5 | Banderuola (coda, naso, contrappeso) oppure magneti e coppe | M3x8; 1 M8x25 + dado |
| 6 | Cavo nell'intaglio, coperchio, silicone | 3 M3x8 |

### 9.2 Schermo del BME280 e sonda del terreno (STAMPA.md)
Schermo: 3 inserti M4, 3 tiranti M4 con rondelle e dadi. Sonda: pressacavo PG7, due mezzi tappi, silicone.

### 9.3 Base
| Passo | Cosa (STAMPA.md, "Base stazione") | Viteria |
|-------|------|---------|
| 1 | Inserti in corpo e mensola | 22 inserti M3 (max 5 mm) |
| 2 | **Dadi M5 nelle sedi delle staffe**, poi staffe sulla schiena | 8 dadi M5 autobloccanti; 4 M3x8 |
| 3 | Reofori rifilati a 2,5 mm; scheda | 4 M3x6 |
| 4 | Portabatteria, moduli, fascette, portafusibile sopra la cella | 2 M2.5x6, 4 M2.5x8, 2 fascette da 3,6 |
| 5 | SMA, membrana dello sfiato, rete dello scolo | dado SMA |
| 6 | Cavi dei sensori, J12 (interno), pannello, fili nei morsetti; passacavi, silicone | 4 M3x8; morsetti 0,5-0,6 Nm |
| 7 | Cablaggio di potenza (fase 8) e **collaudo al banco prima di chiudere** | |
| 8 | Cordino espanso d 3 (giunzione in basso), coperchio, serraggio in croce | 6 M3x10 |
| 9 | Sul palo: contenitore, poi mensola e tetto | 8 M5x60; 4 M5x70, 4 dadi; 16 rondelle M5 in tutto |
| 10 | Pannello nelle guide dall'alto, fermo avvitato da sotto il tetto | 2 M3x6; 4 M3x8 (tetto su mensola) |

Da non dimenticare:
- [ ] Cella con il polo + in alto; fusibile e batteria per ultimi, **pannello per ultimo**.
- [ ] Antenna lontana da metallo e batteria.
- [ ] Ansa di gocciolamento sui cavi sotto il contenitore.
- [ ] Sul palo il pannello è orientato a sud (tetto inclinato, default 45°); fra tetto e coperchio almeno 15 mm.
- [ ] Dopo qualche settimana riserrare i bulloni del palo.

## Fase 10: messa in servizio sul palo

1. Collaudo al banco superato, firmware `station-release`, **J5 tolto, JP1 chiuso**.
2. Base accesa e broker attivo.
3. Monta il palo (diametro previsto 40 mm, `da_confermare`), **verticale**.
4. Direzione e velocità su due bracci separati, da parti opposte, con almeno 150 mm di dislivello, banderuola preferibilmente in alto.
5. Schermo del BME280 separato dalla base. Pluviometro in bolla e libero sopra. Sonda interrata al massimo fino alla linea incisa.
6. Inserisci il fusibile, poi collega il pannello.
7. Controlla che arrivino i dati. Intervallo: 600 s.

### Tarature

**Come modificare `config.ini`:** al banco (batteria scollegata, JP1 aperto, J5 montato) modifica `firmware/data/config.ini`, poi `pio run -e station -t uploadfs`.
`uploadfs` sostituisce il file sulla scheda: tieni nel file **tutti** i valori già tarati.
Per le prove puoi ridurre `interval_s` (sotto 80 s viene alzato da solo). **Rimettilo a 600.**

#### Pluviometro (`rain_mm_per_pulse`, default 0.4743 `da_confermare`)

1. Misura il diametro interno dell'imbocco e calcola l'area A in cm².
2. Versa lentamente un volume noto V (ml), goccia a goccia. Un flusso equivalente a oltre 1000 mm/h fa sospendere il conteggio.
3. Aspetta il ciclo successivo e leggi di quanto è salito `rc` (entità "Contatore pioggia"): N impulsi.
4. `rain_mm_per_pulse = (10 x V / A) / N`.
5. Ripeti e fai la media. Non premere reset durante la prova.

#### Anemometro (`wind_mps_per_hz`, default 0.667 `da_confermare`)

Il default deriva da un'ipotesi sul rotore: il valore vero si conosce solo tarando.
1. Verifica a mano: **2 chiusure del reed per giro** (tester in continuità, cavo scollegato dalla scheda). Se sono 4, vedi `STAMPA.md`.
2. Confronta con un anemometro di riferimento, con vento costante, su più letture.
3. `nuovo = vecchio x (vento di riferimento / ws della stazione)`.

#### Nord (`north_offset_deg`, `wind_dir_invert`)

1. Con `north_offset_deg = 0` e `wind_dir_invert = 0`, gira la banderuola in senso orario (vista dall'alto) e leggi `wd` a più posizioni.
2. Se `wd` **cala**, metti `wind_dir_invert = 1`.
3. Allinea il naso della banderuola alla "N" incisa sul corpo e leggi `wd` (con offset 0):
   - se `wind_dir_invert = 0`: `north_offset_deg = wd`;
   - se `wind_dir_invert = 1`: `north_offset_deg = 360 - wd`.
4. Ruota il corpo nel collare finché la "N" punta al nord geografico, poi stringi la M4.
5. Controlla: naso a Nord → `wd` circa 0; a Est → circa 90.

#### Sonda terreno (`soil_raw_dry`, `soil_raw_wet`, `soil_raw_min`)

Serve il log dell'ambiente `station` (riga `soil raw`), con la USB collegata.
1. Sonda asciutta in aria: annota il valore → `soil_raw_dry` (default 3000).
2. Sonda in acqua **fino alla linea, mai oltre**: annota → `soil_raw_wet` (default 1300).
3. `soil_raw_min` (default 200) deve restare sotto entrambi: sotto quella lettura la sonda è considerata assente.
4. Carica il nuovo `config.ini`. In aria `soil` circa 0, in acqua circa 100.

## Se la stazione tace

| Causa | Come capirlo |
|-------|--------------|
| `uploadfs` mai fatto o `config.ini` errato | log `station`: `config result 2` |
| Batteria sotto 3,3 V | log: `low battery` |
| Base spenta o fuori portata | log: `ack 0` |
| Antenna o modulo radio | log: `radio error` |
| Al sole non carica | LED D12 e D13 spenti: NTC staccata, cella fredda o calda, pannello invertito |

Il firmware non ha LED di stato. D12 (rosso, in carica) e D13 (verde, carica finita) sono del caricatore.
