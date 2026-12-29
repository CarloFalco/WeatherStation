# hardware/

Schema e PCB della stazione, KiCad 10. Requisiti: `docs/spec/01-elettronica.md`, `docs/spec/04-pcb.md`.
**Attenzione: schema con alimentazione integrata (D-044, D-045) già aggiornato; `.kicad_pcb`, gerber, STEP, PDF 1:1 e `meccanica.yaml` sono ancora
quelli della versione precedente (100 x 121, caricatore esterno) e NON corrispondono. `build_pcb.py` funzionerà dopo il nuovo piazzamento.**

Stato: **progettato**. ERC, DRC, netlist e gerber verificati via software; nulla è stato provato su hardware.

## Struttura
| Percorso | Contenuto |
|----------|-----------|
| `weatherstation.kicad_sch`, `.kicad_pcb`, `.kicad_pro` | schema, scheda, regole: **generati**, si modificano gli script |
| `sym-lib-table`, `fp-lib-table` | libreria locale + sole librerie standard usate (ERC e DRC indipendenti dalla configurazione dell'utente) |
| `lib/` | simboli e footprint locali: DevKitC-1, modulo LoRa, presa RJ, alimentazioni 3V3 / 3V3_SW / VBAT |
| `scripts/` | `build_schema.py` e `build_pcb.py` lanciano tutto il resto; `calcoli.py` riproduce i numeri sotto |
| `sbroglio/` | DSN e SES di Freerouting, versionati: `build_pcb.py` ricostruisce da qui le stesse piste |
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
Senza `--esporta` il `.kicad_pcb` viene cancellato e ricostruito: le modifiche fatte a mano si perdono.
Dopo l'import delle piste `gen_pcb.py` aggiunge le via GND di cucitura vicino a J17. Se piazzamento o netlist cambiano, lo script chiede `--sbroglia`.
Su questo PC `kicad-cli` a volte si blocca a CPU ferma, a prescindere dai file: gli script lo terminano e riprovano.

ERC: 0 errori, 0 warning, nessuna esclusione. I PWR_FLAG (VBAT, 3V3, 3V3_SW, GND, VPV, BAT_N, VCC di U4) sono necessari perché quelle reti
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
| Q4, Q5 AO3401A | `AO3401A` / SOT-23_Handsoldering | 1 G, 2 S, 3 D | DS `ao3401a_datasheet.pdf` p. 1 |
| Q6 MMBT3906, Q9 MMBT3904 | libreria KiCad / SOT-23_Handsoldering | 1 B, 2 E, 3 C | DS `mmbt3906_diodes_datasheet.pdf`, `mmbt3904_diodes_datasheet.pdf` p. 1 |
| U3 CN3791 | locale / SSOP-10 passo 1,00 con piazzole allungate | 1 VG, 2 GND, 3 CHRG, 4 DONE, 5 COM, 6 MPPT, 7 BAT, 8 CSP, 9 VCC, 10 DRV | DS `cn3791_en_datasheet.pdf` p. 1, 3, 11 |
| U4 DW01A | `DW01A` / SOT-23-6_Handsoldering | 1 OD, 2 CS, 3 OC, 4 TD, 5 VCC, 6 GND | DS `dw01a_hmsemi_datasheet.pdf` p. 2 |
| L1 CDRH127-470 | `L` / L_12x12mm_H8mm | piazzole 2,9 x 5,4, ingombro 12,8, uguali al disegno | DS `cdrh127_sumida_datasheet.pdf` p. 1 |
| Q2 2N3904 | `2N3904` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `2n3904_datasheet.pdf` p. 1 |
| Q2 alternativa PN2222A | stesso footprint | 1 E, 2 B, 3 C | RIF `pn2222a_datasheet.pdf` p. 2 |
| Q3 PN2907A | `Q_PNP_EBC` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `pn2907a_datasheet.pdf` p. 2 |
| D1-D5 BAV99 | locale / SOT-23_Handsoldering | 1 anodo A1 (GND), 2 catodo K2 (alimentazione), 3 comune (linea) | DS `bav99_diodes_datasheet.pdf` p. 1; il simbolo KiCad ha i nomi dei pin 1 e 2 scambiati, quindi non è usato |
| D9, D10 BAT54; D8 BZX84C10 | locali / SOT-23_Handsoldering | 1 A, 2 NC, 3 K | DS `bat54_diodes_datasheet.pdf` p. 1, `bzx84c_diodes_datasheet.pdf` |
| D6, D7 STPS2H100A | `D_Schottky` / D_SMA_Handsoldering | 1 K (fascia), 2 A | DS `stps2h100_datasheet.pdf` p. 1 |
| D11 SA5.0A | `D_Zener` / DO-15 P10.16 | 1 K (fascia), 2 A | DS `sa5.0a_datasheet.pdf` |
| J11-J16 RJ 6P6C | locale / da `RJ25_Wayconn_MJEA-660X1` | 1, 3, 5 fila lontana dai perni; 2, 4, 6 fila vicina; passo 1,02, file 2,54, perni 2,3 a 12,00 | DS `rj25_wayconn_mjea-660x1_drawing.pdf` |
| J17 LoRa | locale / locale | 1 GND, 2 DIO0, 3 RESET, 4 NSS, 5 SCK, 6 MISO, 7 MOSI, 8 3V3 | spec 01; RIF `WeatherStationV2.pdf` (CN1) |
| J19, J20, J24 morsetti | `Screw_Terminal` / locali, da Phoenix MKDS 1,5/n-5,08 | J19, J24: 1 = +, 2 = -; J20: 1 POW, 2 CH1, 3 CH2, 4 CH3 | DS `phoenix_mkds_1.5_datasheet.pdf`; nomi del modulo dalle foto in `docs/INA3221/` |
| J10 batteria | `Conn_01x02` / JST XH B2B-XH-A | 1 +, 2 - (scelta di progetto) | libreria KiCad, disegno JST non consultato; polarità da_confermare |
| F1 | `Polyfuse` / Bourns MF-RHT100 | non polarizzato | libreria KiCad, datasheet Bourns non scaricabile (403) |

`verifica_netlist.py` controlla inoltre che ogni pin di simbolo abbia la piazzola omonima e che tutti i footprint siano THT.

**RJ e scheda v1.0**: le coordinate dei fori lette in `WeatherStationV2_PCB.pdf` coincidono con il footprint scelto
(passo 1,02; file 2,54; perni a 12,00 e a 2,30 dalla fila vicina; corpo 12,2 x 13,0; stesso ordine del pin 1).
I connettori usati sulla v1.0 dovrebbero quindi entrare; resta il controllo con la stampa 1:1.

**LoRa**: sulla v1.0 il connettore ha passo **2,50** mm (tipo JST XH), non 2,54 come nella spec. J17 ha quindi due file di fori in
parallelo: strip 2,54 e JST XH 2,50. Se ne monta una sola. **La presa XH va montata con le tacche verso la fila 2,54**, come sulla v1.0:
con le tacche in alto il pin 1 (GND) è a destra. È l'opposto della numerazione JST standard; girandola, il vecchio cavo scambia GND e 3V3.
Col cavo v1.0 controllare comunque GND e 3V3 al tester prima di inserire il modulo.

## Scheda
- 100 x 121 x 1,6 mm, 2 strati, solo THT, piano GND sui due lati. Piste segnale 0,4 mm, alimentazione 1,0 mm, potenza 2,0 mm, isolamento 0,25 mm
  (0,30 sulla potenza), via 0,8/0,4. I 21 mm oltre i 100 sono la fascia dei morsetti sul bordo alto (D-036): nei 100 x 100 non c'era un bordo libero di 84 mm.
  Regole nel `.kicad_pro`, tutte più larghe dei minimi JLCPCB (`docs/riferimenti/jlcpcb_capabilities.md`).
- Prese RJ sul bordo inferiore, a filo. DevKit coricata: USB a filo del bordo destro, antenna verso l'interno. L'antenna della DevKit non è usata
  (SYS-05); la zona sotto è comunque senza rame. Zona LoRa 30 x 30 mm senza rame sui due lati.
- Cablaggio di pannello, caricatore, batteria e INA3221: `docs/cablaggio-alimentazione.md` (da aggiornare a D-044). Sotto i morsetti non c'è piano GND.
- Dopo la saldatura **rifilare i reofori**: quelli di Q1 (TO-220) nel modello 3D scendono fino a circa 9,7 mm sotto la faccia superiore.
- Controlli prima dell'ordine: `docs/PRIMA-DI-ORDINARE.md`.
- BAT_N (negativo di J10 e J24) è una rete separata: raggiunge il GND solo attraverso Q7, Q8 e Q1.
- STEP: X e Y come in `meccanica.yaml` (centri dei fori controllati), ma lo zero di Z è la faccia inferiore: z_step = z + 1,6 circa.
- Lo STEP non contiene prese RJ, F1, DevKit e modulo LoRa (nessun modello 3D): gli ingombri sono in `meccanica.yaml`.
- Stampa `fab/weatherstation_pcb_1a1_montaggio.pdf` al 100%: la linea in alto deve misurare 100,0 mm. Poi appoggiare i pezzi.

## Scelte di progetto
- **J5 e pin 3V3** (D-008 ricontrollata): in entrambi gli schemi, v1.2 e v1.4, J1-1 è sulla rete `ESP_3V3`, lato modulo di J5. Nessun pad VMOD.
  Tra v1.2 e v1.4 cambiano solo R6 (10k -> 3,3k), R7 (0 -> 470) e R29 (4,7k -> 10k).
- **Percorso del negativo**: BAT_N (cella) -> Q7 -> Q8 (protezione cella, comandati da U4) -> P_N -> Q1 (inversione) -> GND. Il "-" del pannello è il GND.
- **Batteria invertita**: Q1 non è più comandato dal positivo, che col caricatore acceso lo terrebbe chiuso anche a batteria invertita. Lo accende Q6, la cui base
  torna al negativo della cella: conduce solo se la cella è presente e diritta. Q9 e D9 lo spengono in pochi us se la batteria viene inserita al contrario a caldo.
  `simula_batteria.py` (ngspice, modelli semplificati) ha mostrato che senza Q9 il gate resta vicino alla soglia e che senza D9 POW scende a -3 V: servono entrambi.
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
| J17 | fila 2,54 oppure fila JST XH 2,50 |
| JP5, JP6, JP7 | aperti (default) = la corrente passa nell'INA3221; chiusi = POW unito a CH1, CH2, CH3, stazione senza INA3221 |
| JP8 | aperto (default) = protezione cella attiva; chiuso = cella già protetta di suo |
| D6 | STPS2H100A (perdita minima) oppure uno Schottky SMA a bassa caduta, stesso footprint: 0,3 V di margine in più sul pannello, ma più consumo a riposo |
| J10 / J24 | batteria su connettore JST polarizzato oppure su morsetto, mai entrambi |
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

| Punto di massima potenza del pannello | R22 (1%) | Tensione impostata |
|---|---|---|
| 5,5 V | 32k4 | 5,1 V: sotto il minimo per 0,8 A, carica ridotta |
| **6 V (attuale)** | **36k** | **5,5 V** |
| 9 V | 59k | 8,3 V |
| 12 V | 82k5 | 11,1 V |
| 18 V | 127k | 16,5 V |

R25 (2k2, 1/4 W) regge fino a circa 23 V di pannello: oltre, 4k7.

**VPAN_ADC**: tensione su VPV = tensione sul pin x 9,333 (+/-1,8% per le resistenze). Con ATTEN0 si leggono fino a 9,3 V con +/-0,11 V in più, con ATTEN3 fino a 28 V con +/-0,21 V.

**Riposo a 25 C**: 29 uA tipici, 54 uA nel caso peggiore, limite 80. Caricatore 9-15, protezione DW01A 3-6, comando di Q1 3,4-3,8, D6 e D7 0,1-2.
Perdita dei condensatori, ingressi INA3221 a VS spenta e protezione della cella sono ASSUNTI.
Reed fermo chiuso: RAIN aggiunge 69 uA e nel caso peggiore si supera il limite. ANEMO non aggiunge nulla nella configurazione di default
(pull-up interno spento in deep sleep); costa 33 uA solo con R10 montata e JP4 su 3V3 fisso.

## Casi di guasto
Analisi sullo schema; le righe sulla batteria invertita anche con `simula_batteria.py`. Niente è stato provato al banco.

| Pannello | Batteria | Esito |
|---|---|---|
| no | giusta | normale |
| sì | giusta | carica |
| no | invertita | Q1 aperto, 4 mA in D10. La scheda resta spenta |
| sì | invertita | Q1 aperto: POW a 4,2 V dal caricatore, 8,4 V su Q1 (max 30). 4,6 mA dalla cella. La stazione va solo col sole |
| sì | inserita al contrario a caldo | impulso di circa 20 A per meno di 10 us (AO3400A: 30 A impulsivi), POW non scende sotto 2 V, poi come sopra |
| sì | assente | POW oscilla fra circa 4,0 e 4,2 V (massimo 4,6), stazione alimentata dal sole |
| invertito | qualsiasi | Q5 aperto, nessuna carica |
| sul morsetto BATTERIA, senza batteria | - | **NON PROTETTO**: POW può salire a 7,5-8,6 V, oltre i 6,5 V massimi di U2 e U3 |
| sul morsetto BATTERIA, con batteria su J10 | - | **NON PROTETTO**: il pannello carica la cella senza controllo e U4 non può staccarlo. Mai usare J24 e J10 insieme |
| - | sul morsetto PANNELLO | il caricatore non parte (sotto 5,5 V); se invertita Q5 blocca |

Una batteria lasciata invertita si scarica a 4-5 mA: va raddrizzata, non dimenticata.

## Vincoli per firmware e montaggio
- GPIO6 e GPIO7 in alta impedenza prima di abbassare SENS_EN, altrimenti alimentano 3V3_SW dai diodi e dai pull-up.
- Con J5 tolto il CP2102N è spento: GPIO16/TX alto lo alimenterebbe dal pin. Niente console UART0 in campo; stesso discorso per GPIO8 alto (R6).
- INA3221 (CJMCU-3221, senza modifiche): 4 fili da POW, CH1, CH2, CH3 ai poli con lo stesso nome di J20. I GND accanto ai canali non si collegano.
- La caduta sugli shunt CH3 e CH2 (160 mV a 0,8 A) anticipa la fase a tensione costante; a fine carica vale circa 26 mV.
  Invertendoli i segni di corrente si scambiano senza alcun errore, e `ibat` = CH2 - CH1 risulta sbagliata.
- C1, C4 e C17 di serie a bassa perdita.

## Da confermare
| Parte | Cosa controllare |
|-------|------------------|
| J11-J16 | modello reale delle prese RJ, con stampa 1:1 |
| J10 | polarità dei cavi JST già crimpati: misurarla prima di collegare. 1 = +, 2 = - |
| J17 | passo (2,50 o 2,54), ordine dei pin e ingombro del modulo LoRa; GND e 3V3 del cavo v1.0 al tester |
| J19, J20, J24 | morsetti acquistati: passo 5,08, ingombro, altezza |
| Pannello | tensione di massima potenza e a vuoto: decide R22 |
| L1 | pezzo acquistato: 47 uH schermato, 12 x 12 mm, saturazione >= 2 A |
| U4 | produttore del DW01A: soglie e piedinatura |
| Modulo INA3221 | continuità POW-CHx circa 0,1 ohm |
| F1 | resistenza a freddo (obiettivo <= 0,3 ohm) e piedinatura del pezzo acquistato |
| Q2, Q3, U2 | piedinatura del produttore effettivamente comprato |
| C1, C4, C7, C17 | diametro e passo del pezzo comprato (footprint: 5 mm / 2,0 e 8 mm / 3,5) |
| U1 | revisione della DevKit dell'utente (schemi verificati: v1.2 e v1.4) |
