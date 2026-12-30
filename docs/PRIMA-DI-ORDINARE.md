# Prima di ordinare il PCB

> La scheda **rev 3.0** ha superato la verifica indipendente sui file. Puoi ordinarla **solo dopo aver completato questa lista**: nulla è stato provato su hardware.
> I gerber di `v4.0.0-alpha.4` sono superati: non usarli.

Controlli da fare con i pezzi in mano. Finché una casella è vuota, non ordinare.
Se qualcosa non torna, annota cosa e di quanto, e fermati.

Servono: stampante, righello o calibro, tester, i pezzi elencati sotto. La lista completa è in `hardware/fab/weatherstation_bom.csv`.

## 1. Stampa in scala reale
- [ ] Stampa `hardware/fab/weatherstation_pcb_1a1_montaggio.pdf` al **100%**, senza "adatta alla pagina".
- [ ] La linea di controllo in alto misura **100,0 mm** (accettabile 99,7-100,3). Altrimenti correggi la scala e ristampa.
- [ ] Il contorno della scheda misura **100 x 121 mm**.
- [ ] Incolla il foglio su cartone sottile, per infilare i piedini.

## 2. Pezzi da appoggiare sul foglio

**Modulo radio RFM95W (U6)**, a sinistra in basso
- [ ] Sul retro del modulo è segnata la casella **868 MHz**.
- [ ] Misura circa 16 x 16 mm, 16 piazzole a mezzo foro, passo 2 mm.
- [ ] I nomi sul retro coincidono con: 1 GND, 2 MISO, 3 MOSI, 4 SCK, 5 NSS, 6 RESET, 7 DIO5, 8 GND, 9 ANA (antenna), 10 GND, 11 DIO3, 12 DIO4, 13 3.3V, 14 DIO0, 15 DIO1, 16 DIO2.
- [ ] Le piazzole del foglio sporgono dal modulo: ci arriva la punta del saldatore.
- [ ] Sul foglio il pin 1 è in basso a destra, ANA in alto a sinistra.

**Antenna (J27 U.FL o J28 SMA)**, bordo sinistro
- [ ] Hai scelto quale dei due: J27 con R48, oppure J28 con R49.
- [ ] Il cavetto si innesta sul connettore scelto (U.FL-SMA, oppure SMA-SMA con J28) e finisce su un'antenna **868 MHz, 50 Ω**.
- [ ] J28, se usato, è l'Amphenol 901-143: piedini e forma coincidono; sporge dal bordo sinistro di circa 6,8 mm.

**Induttanza L1**, in alto al centro
- [ ] 47 µH (per il pannello da 6 V), schermata, 12 x 12 mm, altezza circa 8 mm, saturazione almeno 2 A.

**Connettori JST**, bordo alto a sinistra
- [ ] J10: JST XH 2 poli, passo 2,50.
- [ ] J26: JST PH 2 poli, passo 2,00.
- [ ] Hai i connettori volanti e i contatti (XHP-2 + SXH, PHR-2 + SPH).

**Morsetti a vite**, bordo alto
- [ ] J19 (2 poli, a destra) e J20 (4 poli, al centro sinistra): passo **5,08 mm**, corpi dentro la sagoma, viti raggiungibili da sopra.
- [ ] Oltre il bordo alto restano 20-25 mm per piegare i cavi.

**Prese RJ (J11-J16)**, bordo basso
- [ ] I 6 piedini e i 2 perni cadono al centro dei cerchi.
- [ ] La faccia della presa è a filo del bordo; sei affiancate ci stanno; i cavi si inseriscono e si sganciano.

**DevKit ESP32-C6 (U1)**, a destra
- [ ] File di pin a **22,86 mm**, 16 pin per lato.
- [ ] Versione della DevKit: controllati gli schemi **v1.2 e v1.4**. Se è un'altra, segnalalo.
- [ ] Il ponticello **J5** ("ESP_3V3") si può togliere.
- [ ] Le prese USB guardano il bordo destro; il cavo si inserisce. L'antenna della DevKit sporge verso l'interno della scheda.

**Altri pezzi**
- [ ] Viti M3 dei fori di fissaggio: testa sotto i 6 mm oppure rondella di **nylon**. Accanto al foro in basso a destra (H4) passa una pista.
- [ ] SW1 (bordo destro), D12 e D13 (in alto a destra), F1 (sotto JP5-JP7).
- [ ] Elettrolitici nei loro cerchi: C4 (in basso a sinistra), C18 (in alto a destra), C22 (sotto J20), C1, C7, C17.

## 3. Batteria, NTC, pannello

- [ ] **Cella** 18650, meglio con protezione integrata. Marca e modello: ________
- [ ] **Fusibile 2 A** con portafusibile in linea.
- [ ] **Cavo batteria**: cavo collegato alla sola cella, misura il connettore. Il + deve finire sul pin 1 di J10. Se è al contrario, sposta i contatti.
- [ ] **NTC** 10 kΩ 2%, B 3977 (es. NTCLE100E3103GB0). A 25 °C misura circa 10 kΩ. Con un B diverso le soglie si spostano.
- [ ] **Pannello**: tensione a vuoto al sole ________ V, col segno. **Mai oltre 28 V, nemmeno col gelo.**
- [ ] R22 adatta al pannello (36 kΩ per 6 V): tabella in `hardware/README.md`. Per altri pannelli cambiano anche L1 e R25.

## 4. Componenti

- [ ] **Modulo INA3221** (CJMCU-3221): POW-CH1, POW-CH2, POW-CH3 circa 0,1 Ω; shunt R100.
- [ ] **Protezione U4**: DW01A in SOT-23-6. Annota il produttore: ________. Le soglie e la piedinatura coincidono con `hardware/datasheet/dw01a_hmsemi_datasheet.pdf` (2,4 V e 4,3 V).
- [ ] **U3** CN3791 in SSOP-10; **U5** LM2903B in SOIC-8 (non LM393).
- [ ] SOT-23 con la sigla giusta: AO3400A (Q1, Q7, Q8), AO3401A (Q4, Q5, Q10), MMBT3906 (Q6), MMBT3904 (Q9, Q11), BAV99 (D1-D5), BAT54 (D9, D10, D14), BZX84C10 (D8).
- [ ] D6, D7: STPS2H100A (SMA). D11: SA5.0A.
- [ ] **R1** 0,15 Ω 1206. **R10, R33, C26, C30, C31, R50, R51 non si montano**; con l'antenna U.FL nemmeno R49 e J28.
- [ ] **F1** (ripristinabile, 1 A): resistenza a freddo al massimo circa 0,3 Ω.
- [ ] Piedinatura TO-92 del produttore comprato:

| Pezzo | Codice | 1 | 2 | 3 |
|-------|--------|---|---|---|
| Q2 | 2N3904 o PN2222A | Emettitore | Base | Collettore |
| Q3 | PN2907A | Emettitore | Base | Collettore |
| U2 | MCP1700-3302E/TO | GND | VIN | VOUT |

- [ ] Elettrolitici:

| Sigla | Valore | Diametro / passo |
|-------|--------|------------------|
| C1, C7, C17 | 10 µF 25 V | 5 / 2,0 mm |
| C4 | 220 µF 10 V | 8 / 3,5 mm |
| C18 | 100 µF 35 V | 8 / 3,5 mm |
| C22 | 47 µF 16 V | 6,3 / 2,5 mm |

- [ ] C19 (10 µF **50 V**) e C23 (10 µF 25 V), 1206: tienili separati.
- [ ] Pulsante SW1 6 x 6 mm; LED D12 (rosso) e D13 (verde) da 3 mm.

## 5. Ordine su JLCPCB
L'ordine lo fai tu, **solo con tutte le caselle spuntate**. File: `hardware/fab/weatherstation_gerber_jlcpcb.zip` della rev 3.0, senza scompattarlo.

| Voce | Valore |
|------|--------|
| Base Material | FR-4 |
| PCB Qty | a tua scelta (nessun documento del progetto la fissa) |
| Layers | 2 |
| Dimensions | 100 x 121 mm (oltre 100 x 100 il prezzo può salire) |
| PCB Thickness | 1,6 mm (la linea d'antenna è calcolata per questo spessore) |
| Outer Copper Weight | 1 oz |
| PCB Color | a scelta |
| Surface Finish | HASL lead free |
| PCB Assembly | **No** (scheda nuda) |

- [ ] Anteprima: contorno rettangolare, 4 fori di fissaggio, J20 e J19 in alto, 6 prese RJ in basso, scritta "WeatherStation v3.0" leggibile.
- [ ] Rileggi le capacità su https://jlcpcb.com/capabilities/pcb-capabilities (estratto in `docs/riferimenti/jlcpcb_capabilities.md`). La scheda usa piste da 0,3 mm in su, isolamento 0,25 mm e fori via da 0,3 mm in su.
- [ ] Alcune sigle in serigrafia sono alte 0,8 mm, sotto il minimo di 1,0 mm di JLCPCB: possono venire poco leggibili. Non è un difetto elettrico.
- [ ] Se JLCPCB propone una modifica ai file, non accettarla alla cieca.

## Fatto
- [ ] Tutte le caselle sono spuntate. Data: ____________
