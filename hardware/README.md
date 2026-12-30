# hardware/

Schema e PCB della stazione, KiCad 10. Requisiti: `docs/spec/01-elettronica.md`, `docs/spec/04-pcb.md`.
Scheda revisione 3.0: alimentazione integrata (D-044, D-045), blocco gelo (D-048), modulo radio saldato (D-049).

Stato: **progettato**. ERC, DRC, netlist e gerber verificati via software; nulla è stato provato su hardware.

## Struttura
| Percorso | Contenuto |
|----------|-----------|
| `weatherstation.kicad_sch`, `.kicad_pcb`, `.kicad_pro` | schema, scheda, regole: **generati**, si modificano gli script |
| `sym-lib-table`, `fp-lib-table` | libreria locale + sole librerie standard usate (ERC e DRC indipendenti dalla configurazione dell'utente) |
| `lib/` | simboli e footprint locali: DevKitC-1, RFM95W con piazzole lunghe, presa RJ, alimentazioni 3V3 / 3V3_SW / VBAT |
| `scripts/` | `build_schema.py` e `build_pcb.py` lanciano tutto il resto; `calcoli.py` riproduce i numeri sotto |
| `sbroglio/` | DSN e SES di Freerouting, versionati: `build_pcb.py` ricostruisce da qui le stesse piste |
| `weatherstation.kicad_dru` | regola aggiuntiva del DRC: piano GND a 2 mm dal negativo della cella (generata) |
| `meccanica.yaml` | sagoma, fori, ingombri per il CAD |
| `datasheet/` | datasheet dei componenti aggiunti |
| `fab/` | PDF schema, BOM, zip gerber + drill, PDF PCB 1:1, STEP, render, rapporti ERC e DRC |

## Comandi
Dalla radice del repository. Se KiCad non è nel percorso utente predefinito, impostare `KICAD_ROOT`; per Freerouting `FREEROUTING_JAR`.
```
.venv\Scripts\python.exe hardware\scripts\build_schema.py            # librerie, schema, ERC, netlist, PDF, BOM
.venv\Scripts\python.exe hardware\scripts\build_pcb.py               # scheda dalle piste salvate, DRC, export, meccanica.yaml
.venv\Scripts\python.exe hardware\scripts\build_pcb.py --esporta     # non tocca la scheda: solo DRC, export, meccanica.yaml
.venv\Scripts\python.exe hardware\scripts\build_pcb.py --sbroglia    # come il primo, ma rilancia Freerouting (tracciato nuovo da riverificare)
```
`build_pcb.py` controlla anche: `verifica_pcb.py` (vincoli di disposizione: larghezze, distanze, Kelvin, isolamento della cella, massa sotto l'antenna) e
`verifica_gerber.py` (contorno, fori e reti ricostruite dal rame dei gerber). Tutti e due provano anche difetti inseriti apposta, che devono essere trovati.

Senza `--esporta` il `.kicad_pcb` viene cancellato e ricostruito: le modifiche fatte a mano si perdono.
Se piazzamento o netlist cambiano, lo script chiede `--sbroglia`.
Su questo PC `kicad-cli` a volte si blocca a CPU ferma, a prescindere dai file: gli script lo terminano e riprovano.

ERC: 0 errori, 0 warning, nessuna esclusione. I PWR_FLAG (VBAT, 3V3, 3V3_SW, GND, VPS, VPV, BAT_N, VCC di U4) sono necessari perché quelle reti
sono alimentate attraverso fusibile, ponticello, transistor e connettore, che KiCad vede come passivi.
DRC con `--schematic-parity`: 0 errori, 0 warning, 0 reti non collegate, nessuna esclusione né regola allentata.

## Verifica pin per pin
"p." = pagina del PDF. RIF = `docs/riferimenti/`, DS = `hardware/datasheet/`.

| Rif. | Simbolo / footprint | Pin | Fonte |
|------|---------------------|-----|-------|
| U1 DevKitC-1 | locale / locale | J1: 3V3 RST 4 5 6 7 0 1 8 10 11 2 3 5V GND NC; J3: GND 16 17 15 23 22 21 20 19 18 9 GND 13 12 GND NC | RIF `esp32-c6-devkitc-1_schematic_v1.4.pdf` e `_v1.2.pdf` p. 2, riquadro "Pin Header" |
| U1 quote | file a 22,86, passo 2,54, scheda 25,40 x 51,80, 12,125 dall'ultimo pin al bordo USB, antenna 18,00 che sporge 6,35 oltre il bordo | pin 1 di J1 in alto a sinistra, USB in basso | RIF `esp32-c6-devkitc-1_dimensions_v1.2.pdf` |
| U2 MCP1700-3302E/TO | `MCP1700x-330xxTO` / TO-92_Inline_Wide | 1 GND, 2 VIN, 3 VOUT | RIF `mcp1700_datasheet.pdf` p. 1 |
| Q1, Q7, Q8 AO3400A | `AO3400A` / SOT-23_Handsoldering | 1 G, 2 S, 3 D | DS `ao3400a_datasheet.pdf` p. 1 |
| Q4, Q5, Q10 AO3401A | `AO3401A` / SOT-23_Handsoldering | 1 G, 2 S, 3 D | DS `ao3401a_datasheet.pdf` p. 1 |
| Q6 MMBT3906; Q9, Q11 MMBT3904 | libreria KiCad / SOT-23_Handsoldering | 1 B, 2 E, 3 C | DS `mmbt3906_diodes_datasheet.pdf`, `mmbt3904_diodes_datasheet.pdf` p. 1 |
| U3 CN3791 | locale / SSOP-10 passo 1,00 con piazzole allungate | 1 VG, 2 GND, 3 CHRG, 4 DONE, 5 COM, 6 MPPT, 7 BAT, 8 CSP, 9 VCC, 10 DRV | DS `cn3791_en_datasheet.pdf` p. 1, 3, 11 |
| U4 DW01A | `DW01A` / SOT-23-6_Handsoldering | 1 OD, 2 CS, 3 OC, 4 TD, 5 VCC, 6 GND | DS `dw01a_hmsemi_datasheet.pdf` p. 2 |
| U5 LM2903B | locale / SOIC-8 passo 1,27 | 1 1OUT, 2 1IN-, 3 1IN+, 4 GND, 5 2IN+, 6 2IN-, 7 2OUT, 8 VCC | DS `lm393_lm2903_ti_datasheet.pdf`, sezione "Pin Configuration" |
| L1 CDRH127-470 | `L` / L_12x12mm_H8mm | piazzole 2,9 x 5,4, ingombro 12,8, uguali al disegno | DS `cdrh127_sumida_datasheet.pdf` p. 1 |
| Q2 2N3904 | `2N3904` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `2n3904_datasheet.pdf` p. 1 |
| Q2 alternativa PN2222A | stesso footprint | 1 E, 2 B, 3 C | RIF `pn2222a_datasheet.pdf` p. 2 |
| Q3 PN2907A | `Q_PNP_EBC` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `pn2907a_datasheet.pdf` p. 2 |
| D1-D5 BAV99 | locale / SOT-23_Handsoldering | 1 anodo A1 (GND), 2 catodo K2 (alimentazione), 3 comune (linea) | DS `bav99_diodes_datasheet.pdf` p. 1; il simbolo KiCad ha i nomi dei pin 1 e 2 scambiati, quindi non è usato |
| D9, D10, D14 BAT54; D8 BZX84C10 | locali / SOT-23_Handsoldering | 1 A, 2 NC, 3 K | DS `bat54_diodes_datasheet.pdf` p. 1, `bzx84c_diodes_datasheet.pdf` |
| D6, D7 STPS2H100A | `D_Schottky` / D_SMA_Handsoldering | 1 K (fascia), 2 A | DS `stps2h100_datasheet.pdf` p. 1 |
| D11 SA5.0A | `D_Zener` / DO-15 P10.16 | 1 K (fascia), 2 A | DS `sa5.0a_datasheet.pdf` |
| J11-J16 RJ 6P6C | locale / da `RJ25_Wayconn_MJEA-660X1` | 1, 3, 5 fila lontana dai perni; 2, 4, 6 fila vicina; passo 1,02, file 2,54, perni 2,3 a 12,00 | DS `rj25_wayconn_mjea-660x1_drawing.pdf` |
| U6 RFM95W-868S2 | `RFM95W-868S2` / locale, da `HOPERF_RFM9XW_SMD` | 1 GND, 2 MISO, 3 MOSI, 4 SCK, 5 NSS, 6 RESET, 7 DIO5, 8 GND, 9 ANT, 10 GND, 11 DIO3, 12 DIO4, 13 3V3, 14 DIO0, 15 DIO1, 16 DIO2 | RIF `rfm95w_datasheet.pdf` p. 10-11 (fig. 2, tab. 2) e p. 122 (fig. 57: 16 x 16, passo 2, primo pin a 1 dal bordo); uguale alla serigrafia della foto del retro ("ANA" = ANT) |
| J27 U.FL-R-SMT-1 | `Conn_Coaxial` / libreria KiCad | 1 segnale, 2 massa; piazzole 1,0 x 1,05 e 2 da 1,05 x 2,2 | DS `ufl_hirose_datasheet.pdf` p. 3: quote uguali |
| J28 SMA 901-143 | `Conn_Coaxial` / libreria KiCad | 1 centro, 2 quattro piedini a 5,08 | DS `sma_amphenol_901-143_drawing.pdf`: masse 1,70 mm uguali; foro centrale KiCad 1,50 per un pin da 1,27 (il disegno scrive "1,70 min, 5 fori") |
| J26 NTC | `Conn_01x02` / JST PH B2B-PH-K, passo 2,00 | non polarizzato | libreria KiCad; disegno JST PH non consultato |
| J19, J20 morsetti | `Screw_Terminal` / locali, da Phoenix MKDS 1,5/n-5,08 | J19: 1 = +, 2 = -; J20: 1 POW, 2 CH1, 3 CH2, 4 CH3 | DS `phoenix_mkds_1.5_datasheet.pdf`; nomi del modulo dalle foto in `docs/INA3221/` |
| J10 batteria | `Conn_01x02` / JST XH B2B-XH-A | 1 +, 2 - (scelta di progetto) | DS `jst_xh_datasheet.pdf` (3 A con filo AWG 22, da -25 a +85 C); polarità da_confermare |
| F1 | `Polyfuse` / Bourns MF-RHT100 | non polarizzato | libreria KiCad, datasheet Bourns non scaricabile (403) |

`verifica_netlist.py` controlla inoltre che ogni pin di simbolo abbia la piazzola omonima e che non ci siano contenitori vietati (QFN, BGA, piazzole nascoste, passivi sotto 0805).

**RJ e scheda v1.0**: le coordinate dei fori lette in `WeatherStationV2_PCB.pdf` coincidono con il footprint scelto
(passo 1,02; file 2,54; perni a 12,00 e a 2,30 dalla fila vicina; corpo 12,2 x 13,0; stesso ordine del pin 1).
I connettori usati sulla v1.0 dovrebbero quindi entrare; resta il controllo con la stampa 1:1.

**Radio (D-049).** Il modulo RFM95W si salda sulla scheda, con le piazzole allungate di 1 mm verso l'esterno. Solo SPI, NSS, RESET e DIO0 sono collegati.
Dal pin ANT parte una linea a 50 ohm: rete a pi greco (R47 0 ohm in serie, C30 e C31 non montati), poi il bivio con R48 (verso J27 U.FL, montata) e
R49 (verso J28 SMA, non montata). Si monta una sola delle due, così al connettore non usato non resta un moncone di pista.
**Mai trasmettere senza antenna collegata: si può rovinare lo stadio di uscita del modulo.** Per la stessa ragione avvitare l'antenna prima di dare tensione.

Sul PCB: linea coplanare con massa, larga 1,42 mm con 0,25 mm di spazio (FR4 1,6 mm, 2 strati: 50 ohm calcolati, 46-55 con le tolleranze);
via di massa a meno di 5 mm da ogni punto della linea; R48 e R49 hanno la piazzola 1 in comune sul bivio; massa continua sul retro sotto linea e modulo,
nessuna pista sotto il modulo sullo strato superiore. Il datasheet del modulo non chiede zone senza rame: la vecchia zona 30 x 30 non serve, l'antenna è esterna.

## Scheda
- 100 x 121 x 1,6 mm, 2 strati, componenti tutti sul lato superiore, piano GND sui due lati. Segnali 0,4 mm, alimentazione 1,0 mm, isolamento 0,25 mm
  (0,30 sulla potenza). Percorsi di potenza posati a mano da `gen_pcb.py` (elenco `PISTE`): 2,0 mm, 3,0 mm su BUCK_SW, 1,8 mm su BUCK_D,
  1,4 mm verso Q4, C19 e JP7. Freerouting fa solo il resto. Regole nel `.kicad_pro`, tutte più larghe dei minimi JLCPCB (`docs/riferimenti/jlcpcb_capabilities.md`).
- Zone: caricatore in alto a destra, morsetto INA3221 in alto al centro, batteria e NTC in alto a sinistra con sotto protezione e blocco gelo,
  radio sul bordo sinistro, DevKit a destra, sensori in basso. Radio e caricatore distano oltre 25 mm.
- Buck: C19, Q4, D6, D7 in anello di circa 14 x 5 mm; masse di C18, C19, C22, C23, D7 sullo stesso rame largo. CSP e BAT di U3 partono dai bordi interni di R1.
- GND a 2 mm da BAT_N, BAT_M e P_N (piano, regola del DRC). Unica eccezione Q1, che unisce P_N e GND: 1,2 mm tra le sue piazzole, 1,5 mm dalla sua pista GND.
- Valori in serigrafia solo sotto i componenti a fori passanti e L1; per gli SMD c'è il riferimento e il valore sta nella BOM. Dove lo spazio è poco i riferimenti sono alti 0,8 mm.
- Prese RJ sul bordo inferiore, a filo. DevKit coricata: USB a filo del bordo destro, antenna verso l'interno. L'antenna della DevKit non è usata
  (SYS-05); la zona sotto è comunque senza rame.
- Cablaggio: `docs/cablaggio-alimentazione.md`.
- Dopo la saldatura **rifilare i reofori** dei componenti a fori passanti.
- Controlli prima dell'ordine: `docs/PRIMA-DI-ORDINARE.md`.
- BAT_N (negativo di J10) è una rete separata: raggiunge il GND solo attraverso Q7, Q8 e Q1.
- STEP: X e Y come in `meccanica.yaml` (centri dei fori controllati), ma lo zero di Z è la faccia inferiore: z_step = z + 1,6 circa.
- Lo STEP non contiene prese RJ, F1, DevKit, RFM95W e SMA (nessun modello 3D): gli ingombri sono in `meccanica.yaml`.
- Stampa `fab/weatherstation_pcb_1a1_montaggio.pdf` al 100%: la linea in alto deve misurare 100,0 mm. Poi appoggiare i pezzi.

**Posizioni** (mm dall'angolo in basso a sinistra, lato componenti; anche in `meccanica.yaml`)

| Zona | Parti (x, y) |
|---|---|
| Bordo alto | J10 batteria (+ 14,5; - 12,0; y 116); J26 NTC (22-24; 116,5); J20 POW 31,3, CH1 36,3, CH2 41,4, CH3 46,5 (y 116,1); J19 + 84,3, - 89,4 (y 116,1) |
| Antenna, bordo sinistro | J27 U.FL (4,5; 53,6); J28 SMA (4,5; 40,7), sporge 6,8 mm |
| Bordo basso | J11-J16 (assi 11,25-88,75, ogni 15,5) |
| Ponticelli (pin 1) | JP1 (41,2; 63,1); JP2 (59,5; 25,4); JP3 (78,5; 25,4); JP4 (88,6; 49,5); JP5 (31,5; 103,3); JP6 (31,5; 107); JP7 (39,6; 107); JP8 (6; 108); JP9 (17; 85,4) |
| Misura | TP1 VBAT (39,2; 85); TP2 3V3 (45,2; 62,5); TP3 3V3_SW (97,2; 36); TP4 GND (22; 73,5); TP5 POW (26,5; 109,8); TP6 BAT_N (6,2; 111,4); TP7 P_N (7,9; 98,1); TP8 VPV (84,2; 100) |
| Carico di prova 1 kohm | R50 POW-GND (39,2-49,4; 93,4); R51 VBAT-GND (27,5; 67,6-77,8): solo per il collaudo, poi si tolgono |
| Altro | SW1 (92,2; 60,4); D12 "CARICA" (88,3; 96); D13 "PIENA" (93,3; 96); J18 (76-83,6; 62,5) |

## Scelte di progetto
- **J5 e pin 3V3** (D-008 ricontrollata): in entrambi gli schemi, v1.2 e v1.4, J1-1 è sulla rete `ESP_3V3`, lato modulo di J5. Nessun pad VMOD.
  Tra v1.2 e v1.4 cambiano solo R6 (10k -> 3,3k), R7 (0 -> 470) e R29 (4,7k -> 10k).
- **Percorso del negativo**: BAT_N (cella) -> Q7 -> Q8 (protezione cella, comandati da U4) -> P_N -> Q1 (inversione) -> GND. Il "-" del pannello è il GND.
- **Batteria invertita**: Q1 non è più comandato dal positivo, che col caricatore acceso lo terrebbe chiuso anche a batteria invertita. Lo accende Q6, la cui base
  torna al negativo della cella: conduce solo se la cella è presente e diritta. Q6 e D9 prendono il positivo da BAT_P, non dal filo POW del modulo INA3221:
  con qualunque filo del modulo staccato la protezione continua a funzionare.
- **Q9** spegne Q1 di colpo se la batteria viene inserita al contrario a caldo. Il partitore R34/R35 lo fa scattare solo con P_N oltre 3,4 V (2,9-4,3):
  con batteria diritta P_N arriva al più a 2,3 V, con batteria invertita ad almeno 6,5 V. Così una cella scarica collegata al sole si carica subito.
- **U4 a batteria invertita**: due stadi R31/D10 e R36/D14 tengono la sua alimentazione entro -0,3 V. Costo: 21-41 mV sulle soglie di tensione.
- **Blocco gelo** (D-048): U5 confronta l'NTC con soglie ricavate dalla stessa tensione, quindi il risultato non dipende dal pannello (4,5-28 V).
  Q10, contrapposto a Q5, stacca l'ingresso del caricatore. Non si usa il pin MPPT: il datasheet del CN3791 dice solo che serve MPPT > 1,23 V per *iniziare*
  una carica, non che abbassarlo la ferma; senza alimentazione invece il CN3791 è spento per forza e D6 blocca il ritorno dalla batteria.
  Con NTC staccata, in corto o cella oltre 60 C la carica resta bloccata. JP9 chiuso esclude il blocco. Tutto è alimentato dal pannello: di notte consumo zero.
- **Protezione cella**: DW01A con due AO3400A separati, non FS8205A: stesso codice di Q1 e SOT-23 più facile del TSSOP-8 a 0,65 mm. JP8 chiuso la esclude, Q1 resta attivo.
- **Pannello invertito**: Q5 (P-MOSFET in serie) resta spento. D8 limita la sua VGS a 10 V.
- **ESD**: un BAV99 per linea, più la resistenza serie. SA5.0A solo su 3V3_SW (D11). La tenuta a una scarica IEC 61000-4-2 non è stata calcolata né provata.
- **R18-R20 (100k)** su NSS, SCK, MOSI: aggiunta rispetto alla spec, evita ingressi flottanti della radio in deep sleep.
- **C17 e C5** accanto a J1-1: con J5 tolto il modulo perde C1 e C2 della DevKit. **R21** (1 Mohm): senza sonda SOIL_ADC legge 0.
- **Pulsante SW1** (BTN_RESET, GPIO2): premuto 3 s ripristina la configurazione di default. Non è il reset della DevKit e non azzera i contatori.

## Ponticelli
**JP1 (sul PCB) e J5 (sulla DevKit)**

| JP1 | J5 | USB | Esito |
|-----|----|-----|-------|
| chiuso | tolto | no | uso normale in campo |
| chiuso | tolto | sì | ammesso: modulo dal PCB, bridge USB dall'USB, 3V3 separati |
| aperto | montato | sì | programmazione al banco, tutto alimentato dall'USB |
| aperto | montato | no | spento |
| aperto | tolto | - | modulo senza alimentazione: da evitare con USB collegata |
| chiuso | montato | no | da evitare: LED, bridge e LDO della DevKit scaricano la batteria |
| chiuso | montato | sì | **VIETATO**: con batteria assente o scarica VOUT dell'MCP1700 supera VIN + 0,3 V (massimo assoluto) |

**Alternative predisposte (D-021)**

| Scelta | Come |
|--------|------|
| JP2 pluviometro, JP3 anemometro | 1-2 = GND sul pin 2 della presa (cavi v1.0); 2-3 = GND sul pin 3. Scegliere dopo misura col multimetro |
| JP4 pull-up anemometro | aperto e R10 non montata = pull-up interno (default). Con R10 montata: 1-2 = 3V3 fisso, 2-3 = 3V3_SW |
| R48 / R49 | antenna su U.FL J27 (R48, default) oppure su SMA J28 (R49): mai tutte e due |
| JP5, JP6, JP7 | aperti (default) = la corrente passa nell'INA3221; chiusi = POW unito a CH1, CH2, CH3, stazione senza INA3221 |
| JP8 | aperto (default) = protezione cella attiva; chiuso = cella già protetta di suo |
| JP9 | aperto (default) = carica bloccata sotto 0 C; chiuso = sempre permessa |
| D6 | STPS2H100A (default). Un B340A, stesso footprint, darebbe circa il 6% di raccolta e 0,3 V di margine in più, ma il datasheet ammette fino a 500 uA di perdita: il limite di 80 uA a riposo non sarebbe garantito. La stazione usa circa 6,5 mAh al giorno: il 6% non serve |
| Q2 | 2N3904 o PN2222A, stessa piedinatura |

Con R10 montata la chiave `anemo_pullup` del firmware deve essere `external`, altrimenti `internal` (tabella in `firmware/README.md`).
**Da evitare: R10 su 3V3 fisso con `internal`**: il pull-down in deep sleep assorbirebbe circa 23 uA continui a reed aperto.

**Alternative scartate**

| Alternativa | Motivo |
|-------------|--------|
| Ponticello che esclude Q3 (sensori sempre accesi) | l'AS5600 da solo assorbe 6,5 mA |
| Ponticello che esclude Q1 | toglie la protezione da inversione senza che si noti |
| Radio su 3V3_SW | fino a 120 mA in TX: Q3 non è dimensionato per reggerli |
| Ponticello sui pull-up I2C | aprendo il nodo comune SDA e SCL si accoppiano; basta non montare R13 e R15 |
| Diodo tra uscita e ingresso dell'LDO contro l'errore JP1/J5 | rialimenterebbe la batteria dall'USB |
| Morsetto per un pulsante esterno | nessun requisito; si possono usare i fori di SW1 |

## Calcoli (`calcoli.py`)
**Filtro ANEMO.** Con il pull-up interno (45k tipici) e 10 nF la salita dura 0,62 ms. Con R10 il segnale deve salire a 0,75 VDD attraverso 100k: 1,54 ms con 10 nF, 15,4 ms con 100 nF (tolleranze incluse).

| Reed chiuso (quota del giro) | 10 nF | 100 nF |
|---|---|---|
| 20% | 519 Hz, 346 m/s | 52 Hz, 35 m/s |
| 50% | 325 Hz, 216 m/s | 32 Hz, 22 m/s |
| 80% | 130 Hz, 87 m/s | 13 Hz, 9 m/s |

Con 0,667 m/s per Hz, 60 m/s sono 90 Hz: 10 nF basta, 100 nF no. I fronti di salita sono lenti (circa 1 ms tra le soglie):
il firmware deve usare un filtro o un tempo morto per non contare due volte.

**Caduta con batteria a 3,3 V** (serie 0,744 ohm: due shunt INA 0,20, F1 0,30 e cavi 0,10 ASSUNTI, tre AO3400A 0,14; MCU 38 mA):

| TX | Corrente | 3V3 tipico | 3V3 peggiore |
|---|---|---|---|
| +13 dBm RFO | 67 mA | 3,20 V | 3,16 V |
| +17 dBm PA_BOOST | 128 mA | 3,11 V | 3,03 V |
| +20 dBm PA_BOOST | 158 mA | 3,07 V | **2,96 V** |

Il minimo dell'ESP32-C6 è 3,0 V. Il firmware limita la potenza a 14 dBm e non trasmette sotto 3,3 V: resta margine.
MCP1700: 158 mA di picco su 250 ammessi; 142 mW a 4,2 V, +13 K se continui. Condensatori: 1 uF ceramico in ingresso e in uscita come da
datasheet (sez. 5.1, 5.2; ESR 0-2 ohm), più 10 uF in ingresso perché il carico supera 100 mA. C4 (220 uF) sta sull'uscita: il datasheet non dà un massimo.

**Caricatore (CN3791).** Corrente 0,12 V / R1 = 0,80 A (0,73-0,88): 0,27 C su 3000 mAh, circa quanto rende un pannello da 4 W. Tensione di lavoro del pannello
1,205 x (1 + R22/10k) = 5,54 V (5,34-5,75). È sotto i 6 V nominali perché al sole la cella scalda: a 50 C il punto di massima potenza scende a circa 5,5 V (ipotesi -0,35%/K).
Con cella a 4,2 V per 0,4 A servono 5,45 V: **margine quasi nullo**, a fine carica e col caldo la corrente cala. Rendimento stimato 80%, perdite 0,8 W (0,48 in D6).
L1 47 uH: ondulazione 70-150 mA, picco 0,92 A contro 3,6 A di saturazione.

| Pannello (massima potenza) | A vuoto col gelo (stima) | R22 (1%) | Tensione impostata | L1 (Sumida CDRH127) | R25 |
|---|---|---|---|---|---|
| 5,5 V | 8 V | 32k4 | 5,1 V: sotto il minimo per 0,8 A, carica ridotta | 47 uH | 2k2 |
| **6 V (attuale)** | **8,7 V** | **36k** | **5,5 V** | **47 uH** | **2k2** |
| 9 V | 13 V | 59k | 8,3 V | 68 uH, 680MC | 2k2 |
| 12 V | 17,4 V | 82k5 | 11,1 V | 100 uH, 101MC | 2k2 |
| 18 V | 26 V | 127k | 16,5 V | 150 uH, 151MC | 4k7 |

L1 segue la regola del datasheet L > 5 x (VCC - VBAT) uH con VBAT = 3 V. **La tensione a vuoto del pannello, col gelo, non deve mai superare 28 V.**

**Blocco gelo**: blocca a 1,6 C (0,3-2,9 con tutte le tolleranze), riprende a 3,7 C (2,5-5,0); sopra i 60 C (58-63) blocca di nuovo. Vale da 4,5 a 28 V.
È la temperatura della NTC: va tenuta a contatto con la cella. Assorbe circa 1,4 mA dal pannello.

**J10**: 0,88 A di carica contro 3 A del connettore JST XH: bene, con filo AWG 22. Fusibile in linea da **2 A** (D-050), sotto il limite del connettore.
Il connettore è dichiarato da -25 C.

**VPAN_ADC**: tensione su VPS = tensione sul pin x 9,333 (+/-1,8% per le resistenze). Con ATTEN0 si leggono fino a 9,3 V con +/-0,11 V in più, con ATTEN3 fino a 28 V con +/-0,37 V (datasheet ESP32-C6, tab. 5-6: 12 e 40 mV).
Col blocco gelo attivo Q5 conduce solo dal suo diodo interno: si legge circa 0,6 V in meno del pannello.

**Riposo a 25 C**: 30 uA tipici, 60 uA nel caso peggiore, limite 80. Caricatore 9-15, protezione DW01A 3-6, comando di Q1 3,4-3,8, D6 e D7 0,1-2,
tre canali INA3221 1,5-3, perdite inverse di D10 e D14 0,2-4. Blocco gelo: zero.
Perdita dei condensatori, ingressi INA3221 a VS spenta e protezione della cella sono ASSUNTI.
Reed fermo chiuso: RAIN aggiunge 69 uA e nel caso peggiore si supera il limite. ANEMO non aggiunge nulla nella configurazione di default
(pull-up interno spento in deep sleep); costa 33 uA solo con R10 montata e JP4 su 3V3 fisso.

## Casi di guasto
Analisi sullo schema; le righe segnate (S) anche con `simula_batteria.py`. Niente è stato provato al banco.

| Pannello | Batteria | Esito |
|---|---|---|
| no | giusta | normale (S) |
| sì | giusta, anche scarica (2,3-4,2 V), già collegata o inserita al sole | carica (S) |
| no | invertita | Q1 aperto, circa 2 mA dalla cella. La scheda resta spenta (S) |
| sì | invertita | Q1 aperto: 8,4 V su Q1 (max 30), circa 2 mA dalla cella. La stazione va solo col sole (S) |
| sì | inserita al contrario a caldo, anche con rimbalzi | impulso di circa 20 A, in tutto meno di 120 us e 1,5 mJ in Q1 (limiti AO3400A: 30 A impulsivi; energia sotto la curva di impulso singolo del datasheet, ridotta per 60 C); la scheda può riavviarsi; poi come sopra (S) |
| sì | invertita, poi raddrizzata al sole | la carica riparte da sola (S) |
| sì | assente | POW oscilla fra circa 4,0 e 4,2 V (massimo 4,6), stazione alimentata dal sole |
| invertito | qualsiasi | Q5 aperto, nessuna carica |
| - | cavo della batteria sul morsetto PANNELLO | il caricatore non parte (sotto 5,5 V); se invertita Q5 blocca |

| Guasto | Esito |
|---|---|
| filo POW del modulo INA3221 staccato | nessun effetto: gli shunt restano uniti sul modulo; protezione attiva (S) |
| filo CH1 staccato | stazione spenta, la cella si carica (S) |
| filo CH2 staccato | cella isolata: niente carica, stazione accesa solo col sole (S) |
| filo CH3 staccato | nessuna carica, stazione a batteria (S) |
| NTC staccata o in corto | carica bloccata, stazione a batteria (S). Segno visibile: LED rosso e verde spenti al sole |
| cella sotto circa 2 C o sopra 60 C | carica bloccata, anche se era in corso (S) |
| JP9 chiuso | nessun blocco: la cella si può caricare sotto zero |
| radio accesa senza antenna | possibile danno al modulo: nessuna protezione sulla scheda |

Una batteria lasciata invertita si scarica a circa 2 mA: va raddrizzata, non dimenticata.

## Vincoli per firmware e montaggio
- GPIO6 e GPIO7 in alta impedenza prima di abbassare SENS_EN, altrimenti alimentano 3V3_SW dai diodi e dai pull-up.
- Con J5 tolto il CP2102N è spento: GPIO16/TX alto lo alimenterebbe dal pin. Niente console UART0 in campo; stesso discorso per GPIO8 alto (R6).
- INA3221 (CJMCU-3221, senza modifiche): 4 fili da POW, CH1, CH2, CH3 ai poli con lo stesso nome di J20. I GND accanto ai canali non si collegano.
- La caduta sugli shunt CH3 e CH2 (160 mV a 0,8 A) anticipa la fase a tensione costante; a fine carica vale circa 26 mV.
  Scambiando CH3 e CH2 i segni di corrente si scambiano senza alcun errore, e la corrente di batteria, che è quella di CH2, risulta sbagliata.
- C1, C4 e C17 di serie a bassa perdita.

## Da confermare
| Parte | Cosa controllare |
|-------|------------------|
| J11-J16 | modello reale delle prese RJ, con stampa 1:1 |
| J10 | polarità dei cavi JST già crimpati: misurarla prima di collegare. 1 = +, 2 = - |
| Antenna | tipo di cavetto: U.FL (default) o SMA |
| J26 | curva dell'NTC acquistata: 10k a 25 C, B 3977; con un altro B la soglia si sposta |
| J19, J20 | morsetti acquistati: passo 5,08, ingombro, altezza |
| Pannello | tensione di massima potenza e a vuoto: decide R22 |
| L1 | pezzo acquistato: valore dalla tabella dei pannelli, schermato, 12 x 12 mm, saturazione >= 2 A |
| U4 | produttore del DW01A: soglie e piedinatura |
| Modulo INA3221 | continuità POW-CHx circa 0,1 ohm |
| F1 | resistenza a freddo (obiettivo <= 0,3 ohm) e piedinatura del pezzo acquistato |
| Q2, Q3, U2 | piedinatura del produttore effettivamente comprato |
| C1, C4, C7, C17 | diametro e passo del pezzo comprato (footprint: 5 mm / 2,0 e 8 mm / 3,5) |
| U1 | revisione della DevKit dell'utente (schemi verificati: v1.2 e v1.4) |
