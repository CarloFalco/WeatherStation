# Prima di ordinare il PCB

> **NON ORDINARE ORA**: la scheda è in riprogettazione (D-044). I gerber attuali e quelli di `v4.0.0-alpha.4` sono superati.

Controlli da fare con i pezzi in mano. Finché una casella è vuota, non ordinare: un errore qui rende inutilizzabile la scheda.
Se qualcosa non torna, annota cosa e di quanto, e fermati.

Servono: stampante, righello o calibro, tester, i pezzi elencati sotto.

## 1. Stampa in scala reale
- [ ] Stampa `hardware/fab/weatherstation_pcb_1a1_montaggio.pdf` al **100%**, senza "adatta alla pagina".
- [ ] Misura la linea in alto: deve essere **100,0 mm** (accettabile 99,7-100,3). Altrimenti correggi la scala e ristampa.
- [ ] Misura anche il lato verticale della scheda: **121 mm**.
- [ ] Incolla il foglio su cartone o polistirolo sottile, per infilare i piedini.

## 2. Pezzi da appoggiare sul foglio
**Prese RJ (J11-J16)**
- [ ] I 6 piedini e i 2 perni di plastica cadono al centro dei cerchi.
- [ ] La faccia della presa arriva al bordo della scheda.
- [ ] Sei prese affiancate ci stanno e i cavi si inseriscono e si sganciano.

**Morsetti a vite (J19-J25)**
- [ ] Il passo dei morsetti comprati è **5,08 mm** e i due piedini cadono al centro dei cerchi.
- [ ] Ogni morsetto è largo al massimo 11 mm e sette affiancati ci stanno.
- [ ] L'imbocco dei fili guarda il bordo alto e le viti si raggiungono da sopra.

**DevKit ESP32-C6 (U1)**
- [ ] La distanza tra le due file di pin è **22,86 mm** e i 16 pin per lato coincidono.
- [ ] Le prese USB guardano il bordo destro della scheda e il cavo si inserisce.
- [ ] Leggi la versione stampata sulla DevKit: gli schemi controllati sono **v1.2 e v1.4**. Se è un'altra, segnalalo.
- [ ] Trova il ponticello **J5** ("ESP_3V3") e controlla che si possa togliere.

**Modulo LoRa (J17)**
- [ ] L'ordine degli 8 pin scritto sul modulo è: GND, DIO0, RESET, NSS, SCK, MISO, MOSI, 3V3. Se è diverso, **non ordinare**.
- [ ] Il passo coincide con una delle due file: 2,54 mm (strip) oppure 2,50 mm (presa JST XH). Tra il primo e l'ultimo pin ci sono 17,8 mm nel primo caso, 17,5 mm nel secondo.
- [ ] Se il modulo si innesta direttamente: sta nella zona vuota a sinistra della DevKit, non tocca C4 (alto circa 13 mm) né i morsetti, e resta spazio per il cavetto d'antenna.
- [ ] Se usi il cavo della scheda v1.0: la presa XH va con le **tacche verso la fila 2,54**, cioè verso l'alto della scheda.
      Con le tacche in alto il GND è il primo contatto a **destra** e il 3V3 l'ultimo a sinistra.
- [ ] Verifica il cavo v1.0 col tester in continuità: il contatto di destra arriva al GND del modulo, quello di sinistra al 3V3.

## 3. Cavo della batteria (J10)
- [ ] Collega il cavo già crimpato alla sola batteria e misura la tensione sul connettore, senza inserirlo in nulla.
- [ ] Confronta con il disegno: con il connettore JST di J10 al suo posto, il **+** è il contatto verso il basso della scheda (quello quadrato), il **-** quello verso l'alto.
- [ ] Se è al contrario, sposta i contatti nel connettore volante prima di usarlo.
- [ ] J10 e il morsetto 6 "BATTERIA" sono la stessa cosa: se ne usa **uno solo**.
- [ ] Rileggi `docs/cablaggio-alimentazione.md` e controlla di avere i fili per tutti e sette i morsetti.

## 4. Componenti
- [ ] **Batteria**: cella 18650 con protezione integrata. Annota marca e modello.
- [ ] **Fusibile da 3 A con portafusibile in linea** per il filo + della batteria: obbligatorio, va vicino alla cella.
- [ ] **Caricatore solare**: col tester, a modulo scollegato, IN- e BAT- sono in continuità. Annota modello e corrente di carica.
- [ ] **Modulo INA3221**: i tre canali sono isolati fra loro e gli shunt sono da 100 mOhm (sigla R100).
- [ ] **Pannello**: tensione a vuoto misurata sotto il sole, sotto i 20 V. Annotala.
- [ ] **F1** (fusibile ripristinabile, 1 A): misura la resistenza da freddo, deve essere al massimo circa 0,3 ohm. I piedini distano 5,1 mm e sono sfalsati di 1,2 mm.
- [ ] **Piedinatura dei transistor e del regolatore.** Cerca il datasheet del codice **e del produttore** che hai comprato. Guardando il lato piatto con la scritta, piedini in basso, da sinistra a destra:

| Pezzo | Codice | 1 | 2 | 3 |
|-------|--------|---|---|---|
| Q1 | IRLZ44N | Gate | Drain | Source |
| Q2 | 2N3904 o PN2222A | Emettitore | Base | Collettore |
| Q3 | PN2907A | Emettitore | Base | Collettore |
| U2 | MCP1700-3302E/TO | GND | VIN | VOUT |

- [ ] Q1 è proprio **IRLZ44N**: l'IRFZ44N, senza la L, non va bene.
- [ ] **Condensatori elettrolitici**: C1, C7, C17 diametro massimo 5 mm e passo 2 mm; C4 diametro massimo 8 mm e passo 3,5 mm.
- [ ] Pulsante SW1: 6 x 6 mm, piedini a 6,5 x 4,5 mm.
- [ ] La lista completa è in `hardware/fab/weatherstation_bom.csv`. **R10 non si monta.**

## 5. Ordine su JLCPCB
L'ordine lo fai tu. File da caricare: `hardware/fab/weatherstation_gerber_jlcpcb.zip`, senza scompattarlo.

| Voce | Valore |
|------|--------|
| Base Material | FR-4 |
| Layers | 2 |
| Dimensions | 100 x 121 mm (riconosciute da sole) |
| PCB Thickness | 1,6 mm |
| Outer Copper Weight | 1 oz |
| PCB Color | a scelta; il verde di solito è il più rapido |
| Surface Finish | HASL lead free (più facile da saldare e senza piombo) |
| PCB Assembly | **No** (scheda nuda) |

I nomi delle voci possono cambiare: in caso di dubbio lascia il valore predefinito.

- [ ] Le dimensioni riconosciute sono 100 x 121 mm e gli strati sono 2. Oltre i 100 x 100 mm il prezzo può essere più alto.
- [ ] Nell'anteprima vedi il contorno rettangolare, 4 fori grandi di fissaggio, i 7 morsetti in alto e le 6 prese RJ in basso.
- [ ] Sul lato sopra le scritte si leggono dritte ("WeatherStation v2.0" sopra la DevKit).
- [ ] Sul lato sotto si legge dritto "WeatherStation v2.0 lato saldature".
- [ ] A sinistra della DevKit c'è la zona senza rame per la radio.
- [ ] Se JLCPCB segnala un problema o propone una modifica ai file, non accettarla alla cieca: riportala qui.
- [ ] Rileggi le capacità su https://jlcpcb.com/capabilities/pcb-capabilities. La scheda usa: piste 0,4 mm, isolamento 0,25 mm, fori da 0,4 mm in su.

## Fatto
- [ ] Tutte le caselle sopra sono spuntate. Data: ____________
