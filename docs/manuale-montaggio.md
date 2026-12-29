# Manuale di montaggio: stazione meteo e ricevitore base

> **Nulla è stato provato su hardware.** Scheda, firmware e parti stampate sono `progettato` o `verificato-software`.
> Ogni valore di questo manuale viene dai documenti di progetto, non da misure.
> Il collaudo è in [`collaudo.md`](collaudo.md). Se qualcosa non torna, fermati e annotalo.

## ⚠️ Pericoli: leggi prima di tutto

> **BATTERIA.** Una batteria Li-ion in corto o invertita può surriscaldarsi e incendiare fili e piste.
> - **Fusibile da 3 A OBBLIGATORIO** sul filo + della batteria, il più vicino possibile alla cella. Cella **con protezione** integrata.
> - **Batteria invertita su J24 o J10: quasi un corto attraverso il caricatore.** La protezione Q1 salva solo la scheda.
> - Una sola batteria: **J24 oppure J10**, mai insieme.
>
> **PANNELLO.** **Mai il pannello sul morsetto 6 (batteria):** supera i 6,5 V massimi del regolatore e lo distrugge, forse con DevKit e radio.
>
> **ORDINE.** Collega: moduli e fili (fusibile estratto, pannello scollegato o coperto) → controllo polarità col tester → fusibile → **pannello per ultimo**.
> Scollega: **prima il pannello**, poi la batteria.
>
> **USB.** **VIETATO** avere insieme JP1 chiuso, J5 montato e USB collegata (vedi fase 5).
>
> **NEGATIVI.** I morsetti "-" **non** sono il GND della scheda. Non unirli mai.

## Ordine delle fasi

| Fase | Cosa | Batteria collegata |
|------|------|--------------------|
| 0 | Controlli sui pezzi, materiale | no |
| 1 | Saldatura del PCB | no |
| 2 | Prove col tester senza DevKit né moduli | solo per la prova di tensione |
| 3 | Preparazione dei moduli esterni | no |
| 4 | Misura dei cavi e scelta di JP2 e JP3 | no |
| 5 | Ponticelli JP1-JP7 e J5 | no |
| 6 | Firmware della stazione (al banco, da USB) | no |
| 7 | Ricevitore base | no |
| 8 | Cablaggio di potenza e prova al banco | sì |
| 9 | Montaggio meccanico | no durante il lavoro sui fili |
| 10 | Messa in servizio e tarature | sì |

## Fase 0: materiale e attrezzi

Se non hai ancora ordinato la scheda, completa prima [`PRIMA-DI-ORDINARE.md`](PRIMA-DI-ORDINARE.md).

### Elettronica

| Cosa | Note |
|------|------|
| PCB WeatherStation v2.0 (100 x 121 mm) | |
| Componenti di `hardware/fab/weatherstation_bom.csv` | **R10 non si monta** |
| ESP32-C6-DevKitC-1 per la stazione | |
| Modulo LoRa SX1276 868 MHz a 8 pin + antenna | per la stazione: pigtail SMA a paratia + stilo |
| Moduli BME280, AS5600, INA3221 | |
| Sonda capacitiva del terreno (v1.2) | |
| Anemometro (stampato, reed GPS14A) e pluviometro a reed (acquistato) | |
| Caricatore solare 1S (es. CN3791) | IN- e BAT- devono essere uniti |
| Pannello 6 V, circa 4 W | `da_confermare` |
| Cella 18650 protetta (3000 mAh previsti) + portabatteria | `da_confermare` |
| Fusibile 3 A con portafusibile in linea | obbligatorio |
| Cavi RJ a 6 posizioni, fili 0,5-1,5 mm² (AWG 20-16), puntalini | |
| Seconda DevKit + secondo modulo LoRa + antenna | ricevitore base |

Minuteria e parti meccaniche: elenchi in [`../cad/STAMPA.md`](../cad/STAMPA.md).

### Attrezzi

Saldatore e stagno, tronchesi, tester (continuità, prova diodi, volt, ohm, µA e mA), calibro, cacciaviti, crimpatrice per i connettori che userai (JST XH, RJ, puntalini), PC con PlatformIO, cavo USB per la DevKit.
Utile: alimentatore da banco con uscita flottante, regolabile e con limite di corrente.

## Fase 1: saldatura del PCB

Salda dal pezzo più basso al più alto. Misura ogni resistenza col tester prima di saldarla.
Figura di riferimento: `hardware/fab/weatherstation_3d_top.png`.

| N. | Componenti | Orientamento e note |
|----|------------|---------------------|
| 1 | Resistenze (vedi tabella sotto) | nessun verso. **R10 resta vuota** |
| 2 | Diodi D1-D10 (1N4148) | **fascia = K**, verso la piazzola quadrata marcata "K" (in alto) |
| 3 | D11 (SA5.0A) | fascia = K, verso "K" (in alto) |
| 4 | Ceramici: C2, C3 (1 µF); C10 (10 nF); C5, C6, C8, C9, C11-C16 (100 nF) | nessun verso. **C10 è 10 nF, non 100 nF** |
| 5 | Ponticelli a strip JP1-JP7, J18; punti di prova se usi dei pin | |
| 6 | SW1 (pulsante 6x6) | |
| 7 | J17 (LoRa): **una sola delle due file** | vedi sotto |
| 8 | J10 (JST XH batteria) | + è la piazzola quadrata, in basso |
| 9 | U2, Q2, Q3 (TO-92) | lato piatto come in serigrafia. **Verifica la piedinatura del produttore** (tabella sotto) |
| 10 | Strip femmina 2 x 16 per la DevKit (altezza 8,5 mm) | infilale sui pin della DevKit per tenerle allineate, poi togli la DevKit |
| 11 | C1, C7, C17 (10 µF) e C4 (220 µF) | **polarizzati**: + nella piazzola marcata "+". La banda sul corpo è il - |
| 12 | Morsetti J19-J25 | imbocco dei fili verso il bordo alto |
| 13 | Prese RJ J11-J16 | a filo del bordo basso |
| 14 | F1 (PTC 1 A) | nessun verso |
| 15 | Q1 (IRLZ44N, TO-220) | **scritta verso le prese RJ, aletta verso i morsetti**. Non IRFZ44N |

**Resistenze**

| Valore | Sigle |
|--------|-------|
| 100 Ω | R14, R16 |
| 1 kΩ | R9, R11, R17 |
| 4,7 kΩ | R4, R13, R15 |
| 10 kΩ | R1, R2, R5 |
| 47 kΩ | R8, R12 |
| 100 kΩ | R3, R18, R19, R20 |
| 1 MΩ | R21 |

**Piedinatura TO-92 e TO-220** (lato scritto di fronte, piedini in basso, da sinistra)

| Pezzo | 1 | 2 | 3 |
|-------|---|---|---|
| Q1 IRLZ44N | Gate | Drain | Source |
| Q2 2N3904 o PN2222A | Emettitore | Base | Collettore |
| Q3 PN2907A | Emettitore | Base | Collettore |
| U2 MCP1700-3302E/TO | GND | VIN | VOUT |

**J17: scegli una fila**
- Fila "2,54": strip femmina 1x8 (modulo a passo 2,54).
- Fila "XH 2,50": presa JST XH 8 poli (cavo della scheda v1.0). **Tacche verso la fila 2,54**, cioè verso l'alto. Girata, il vecchio cavo scambia GND e 3V3.
- In entrambe il GND è il contatto **a destra**, il 3V3 quello a sinistra.

**Dopo la saldatura**
- [ ] **Rifila tutti i reofori sul lato saldature a 2,5 mm**, soprattutto quelli di Q1.
- [ ] Controlla a vista ponti di stagno e saldature fredde.

## Fase 2: prove col tester PRIMA di DevKit e moduli

DevKit, modulo LoRa, moduli, cavi RJ, batteria e pannello **scollegati**.

### 2.1 Corti (scheda non alimentata)

| Tra | Atteso |
|-----|--------|
| VBAT e GND | nessun corto stabile (un bip breve è il condensatore che si carica) |
| 3V3 e GND | come sopra |
| 3V3_SW e GND | come sopra |
| "-" di un morsetto (es. J24) e GND | **nessuna continuità**. In prova diodi può leggere in un solo verso (diodo interno di Q1) |
| "+" di J24 e "-" di J24 | nessun corto |

### 2.2 Tensioni

Senza il modulo INA3221 la batteria **non** arriva alla scheda. Per questa prova:

1. Metti un cappuccio su **JP5**.
2. Chiudi **JP1**. La DevKit è assente.
3. Prepara la sorgente su J24 (+ a sinistra): alimentatore 3,7-4,2 V con limite di corrente basso, **oppure** la batteria **con il suo fusibile da 3 A**.
4. Controlla la polarità col tester **prima** di collegare.
5. Misura rispetto al punto GND:

| Punto | Atteso | Fonte |
|-------|--------|-------|
| VBAT | circa la tensione su J24 | schema |
| 3V3 | 3,23-3,37 V (3,3 V ±2%) | datasheet MCP1700 |
| 3V3_SW | circa 0 V | spec 01 |

6. Facoltativo: con un filo, porta il punto 3V3 nel foro **"10"** dello strip della DevKit. 3V3_SW deve salire a circa 3,3 V. Togli il filo.
7. **Togli la sorgente e il cappuccio da JP5** (lascialo solo se non userai l'INA3221).

Se 3V3 non è corretta: scollega subito e controlla U2, Q1, JP1.

## Fase 3: preparazione dei moduli esterni

| Modulo | Cosa fare |
|--------|-----------|
| BME280, AS5600, INA3221 | rimuovi il LED di alimentazione |
| AS5600 | configuralo per **3,3 V** (su alcuni moduli serve un ponticello: controlla il tuo modulo; nel modo 3,3 V VDD5V e VDD3V3 sono uniti) |
| Sonda terreno | alimentata a 3,3 V, uscita mai sopra 3,3 V. Molte "v1.2" richiedono un controllo del regolatore di bordo |
| INA3221 | shunt da 100 mΩ (sigla R100); se diversi cambia `shunt_mohm`. Tre canali separati fra loro. Indirizzo atteso 0x40 (A0 a GND). CH1 carico, CH2 batteria, CH3 pannello |

Il modulo specifico non è definito dal progetto: posizione di LED e ponticelli va cercata sul modulo che hai.

### Collegamento dei moduli alle prese RJ

| Presa | pin 2 | pin 3 | pin 4 | pin 5 |
|-------|-------|-------|-------|-------|
| J11 BME280, J12 INA3221, J13 AS5600 | GND | SCL | SDA | 3V3_SW |
| J14 TERRENO | GND | segnale | - | 3V3_SW |
| J15 PIOGGIA, J16 ANEMOM. | GND (JP2/JP3) | GND (JP2/JP3) | contatto | - |

Pin 1 e 6 non collegati.

> ⚠️ **Le prese sono identiche.** Scambiare i cavi può danneggiare un sensore. Etichetta ogni cavo.

La numerazione sulla spina dipende dal cavo: non fidarti dei colori. Controlla col tester, a scheda spenta, con il cavo inserito:

| Filo al modulo | Deve suonare o leggere verso |
|----------------|------------------------------|
| GND | punto GND |
| VCC | punto 3V3_SW |
| SDA | foro "6" della DevKit: circa 100 Ω |
| SCL | foro "7" della DevKit: circa 100 Ω |
| uscita sonda | foro "0" della DevKit: circa 1 kΩ |

## Fase 4: misura dei cavi e scelta di JP2 (pioggia) e JP3 (vento)

Il contatto reed va sempre sul **pin 4**. L'altro filo può essere sul pin 2 (cavi v1.0) o sul pin 3 (cavi con i due poli centrali).

1. Scheda non alimentata, nessun cappuccio su JP2 e JP3.
2. Inserisci il cavo del sensore nella sua presa.
3. Tieni il reed chiuso (magnete vicino).
4. Cerca la continuità:

| Sensore | Puntale fisso | Poi prova |
|---------|---------------|-----------|
| Pluviometro | reoforo alto di **D2** (lato K) | pin 1 (alto) o pin 3 (basso) di **JP2** |
| Anemometro | reoforo alto di **D4** (lato K) | pin 1 (alto) o pin 3 (basso) di **JP3** |

| Suona verso | Cappuccio |
|-------------|-----------|
| pin 1 ("RJ p.2") | **1-2** |
| pin 3 ("RJ p.3") | **2-3** |
| nessuno dei due | il cavo non è compatibile: non mettere cappucci, ricontrolla i fili |

5. Allontana il magnete: il suono deve cessare.

## Fase 5: ponticelli

### JP1 (sul PCB) e J5 (sulla DevKit)

| JP1 | J5 | USB | Esito |
|-----|----|-----|-------|
| chiuso | tolto | no | **uso in campo** |
| chiuso | tolto | sì | ammesso: modulo dal PCB, bridge USB dall'USB |
| aperto | montato | sì | **programmazione al banco** |
| aperto | montato | no | spento |
| aperto | tolto | - | modulo senza alimentazione: da evitare con USB |
| chiuso | montato | no | da evitare: scarica la batteria |
| chiuso | montato | sì | ⛔ **VIETATO**: può danneggiare il regolatore MCP1700 |

### Gli altri

| Ponticello | Posizione normale | Note |
|------------|-------------------|------|
| JP2, JP3 | 1-2 oppure 2-3 | fase 4 |
| JP4 | **aperto** (e R10 non montata) | solo se monti R10: 1-2 = 3V3 fisso, 2-3 = 3V3_SW, e `anemo_pullup = external` |
| JP5, JP6, JP7 | **aperti** | chiusi solo **senza** INA3221 (CH1, CH2, CH3) |

Senza INA3221 usa cappucci da almeno 2 A.

> ⚠️ Non usare `anemo_pullup = external` senza R10: il vento sarebbe inaffidabile. Non montare R10 su 3V3 fisso lasciando `internal`: circa 23 µA continui (calcolati).

## Fase 6: firmware della stazione (lo carichi tu)

Stato al banco: **batteria scollegata, JP1 aperto, J5 montato**, DevKit inserita (porte USB verso il bordo destro), modulo LoRa montato, **antenna collegata prima di accendere**.

1. Controlla `firmware/data/config.ini`. L'`id` è obbligatorio: 1-12 caratteri `A-Z a-z 0-9 - _`, diverso per ogni stazione. Usa il punto decimale, non la virgola.
2. Collega la USB alla porta **UART** della DevKit.
3. Dalla cartella `firmware` (PlatformIO del progetto: `..\.venv\Scripts\pio.exe`):

```
pio run -e station -t upload
pio run -e station -t uploadfs
pio device monitor
```

> ⚠️ **`uploadfs` è obbligatorio.** Carica `config.ini` nel file system. Senza, la stazione **non trasmette**.

4. Nel log cerca la riga `config result`. `config result 2` = configurazione illeggibile o errata.
5. Ambiente `station`: ha i log, serve per il collaudo al banco.
6. **In campo usa `station-release`** (senza log), dopo il collaudo:

```
pio run -e station-release -t upload
```

7. Scollega la USB, **togli J5, chiudi JP1**.

Con J5 tolto e senza USB usa **solo** `station-release`: l'ambiente `station` alimenterebbe il chip USB spento.
Per usare i binari di una release senza compilare: procedura in [`../firmware/README.md`](../firmware/README.md), "Dai binari della release".

### Tasti

| Tasto | Effetto |
|-------|---------|
| Reset della DevKit | riavvia, rilegge `config.ini`, fa subito un ciclo |
| **SW1** premuto 3 s | ⚠️ **riscrive `config.ini` con i default** (perdi le tarature, id `ws-01`) e invia una misura |

## Fase 7: ricevitore base

DevKit + modulo LoRa, senza PCB. Scheda prevista: ESP32-C6-DevKitC-1 (`da_confermare`). J5 montato, alimentazione da USB.

| Modulo LoRa | DevKit |
|-------------|--------|
| 1 GND | GND |
| 2 DIO0 | GPIO23 |
| 3 RESET | GPIO22 |
| 4 NSS | GPIO18 |
| 5 SCK | GPIO21 |
| 6 MISO | GPIO20 |
| 7 MOSI | GPIO19 |
| 8 3V3 | 3V3 (mai 5V) |

1. Controlla l'ordine dei pin scritto sul tuo modulo. Collega l'**antenna** prima di accendere.
2. Copia `gateway/secrets.h.example` in `gateway/secrets.h` (ignorato da git: non versionarlo).

| Voce | Valore |
|------|--------|
| `WIFI_SSID`, `WIFI_PASSWORD` | rete a 2,4 GHz |
| `MQTT_HOST`, `MQTT_PORT` | broker Mosquitto (IP o nome, 1883) |
| `MQTT_USER`, `MQTT_PASSWORD` | `""` se il broker è anonimo |

3. Dalla cartella `firmware`: `pio run -e gateway -t upload`, poi `pio device monitor`.
4. Nel log deve comparire `radio ready`.

### MQTT e Home Assistant

| Topic | Contenuto |
|-------|-----------|
| `meteo/gateway/status` | `online` / `offline` |
| `meteo/<id>/state` | JSON (retained) con le misure, `rssi`, `snr`, `rain_total` |
| `homeassistant/sensor/<id>/<campo>/config` | discovery automatica |

- In Home Assistant serve l'integrazione MQTT collegata allo stesso broker. Compare il dispositivo "Stazione meteo <id>".
- Per le statistiche di pioggia usa **`rain_total`**, non `rain`. Si azzera al riavvio della base.
- Entità non disponibili dopo 7800 s senza dati.
- Fino a 8 stazioni.

## Fase 8: cablaggio di potenza

Segui **[`cablaggio-alimentazione.md`](cablaggio-alimentazione.md)**: morsetti, fili, coppie di serraggio, tabella degli errori. Qui solo gli avvisi.

> ⚠️ **PERICOLO**
> - Lavora con **fusibile della batteria estratto** e **pannello scollegato o coperto**.
> - Etichetta ogni filo con nome e segno: i sette morsetti sono uguali.
> - **Vale la scritta, non la forma della piazzola.** Sui morsetti la quadrata è il "-"; su J10 è il "+".
> - Batteria invertita o uscita del caricatore invertita: **corto attraverso il caricatore**.
> - Pannello sul morsetto batteria: **regolatore distrutto**.
> - Nessun "-" al GND della scheda.
> - Su J10 misura la polarità del cavo crimpato prima di collegarlo.
> - Fusibile dentro **dopo** il controllo col tester. **Pannello per ultimo.**

Poi prova al banco con [`collaudo.md`](collaudo.md) **prima** di chiudere il contenitore.

## Fase 9: montaggio meccanico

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
Per le prove puoi ridurre `interval_s` (sotto 78 s viene alzato da solo). **Rimettilo a 600.**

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
| Antenna o modulo LoRa | log: `radio error` |

Non ci sono LED di stato.
