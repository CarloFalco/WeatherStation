# hardware/

Schema e PCB della stazione, KiCad 10. Requisiti: `docs/spec/01-elettronica.md`, `docs/spec/04-pcb.md`.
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
Dopo l'import delle piste `gen_pcb.py` applica i ritocchi: posizione di C4 e via GND di cucitura vicino a J17. Se piazzamento o netlist cambiano, lo script chiede `--sbroglia`.
Su questo PC `kicad-cli` a volte si blocca a CPU ferma, a prescindere dai file: gli script lo terminano e riprovano.

ERC: 0 errori, 0 warning, nessuna esclusione. I quattro PWR_FLAG (VBAT, 3V3, 3V3_SW, GND) sono necessari perché quelle reti
sono alimentate attraverso fusibile, ponticello, transistor e connettore, che KiCad vede come passivi.
DRC con `--schematic-parity`: 0 errori, 0 warning, 0 reti non collegate, nessuna esclusione né regola allentata.

## Verifica pin per pin
"p." = pagina del PDF. RIF = `docs/riferimenti/`, DS = `hardware/datasheet/`.

| Rif. | Simbolo / footprint | Pin | Fonte |
|------|---------------------|-----|-------|
| U1 DevKitC-1 | locale / locale | J1: 3V3 RST 4 5 6 7 0 1 8 10 11 2 3 5V GND NC; J3: GND 16 17 15 23 22 21 20 19 18 9 GND 13 12 GND NC | RIF `esp32-c6-devkitc-1_schematic_v1.4.pdf` e `_v1.2.pdf` p. 2, riquadro "Pin Header" |
| U1 quote | file a 22,86, passo 2,54, scheda 25,40 x 51,80, 12,125 dall'ultimo pin al bordo USB, antenna 18,00 che sporge 6,35 oltre il bordo | pin 1 di J1 in alto a sinistra, USB in basso | RIF `esp32-c6-devkitc-1_dimensions_v1.2.pdf` |
| U2 MCP1700-3302E/TO | `MCP1700x-330xxTO` / TO-92_Inline_Wide | 1 GND, 2 VIN, 3 VOUT | RIF `mcp1700_datasheet.pdf` p. 1 |
| Q1 IRLZ44N | `IRLZ44N` / TO-220-3_Vertical | 1 G, 2 D (aletta), 3 S | DS `irlz44n_datasheet.pdf` p. 1 |
| Q2 2N3904 | `2N3904` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `2n3904_datasheet.pdf` p. 1 |
| Q2 alternativa PN2222A | stesso footprint | 1 E, 2 B, 3 C | RIF `pn2222a_datasheet.pdf` p. 2 |
| Q3 PN2907A | `Q_PNP_EBC` / TO-92_Inline_Wide | 1 E, 2 B, 3 C | RIF `pn2907a_datasheet.pdf` p. 2 |
| D1-D10 1N4148 | `1N4148` / DO-35 P7.62 | 1 K (fascia), 2 A | DS `1n4148_datasheet.pdf` |
| D11 SA5.0A | `D_Zener` / DO-15 P10.16 | 1 K (fascia), 2 A | DS `sa5.0a_datasheet.pdf` |
| J11-J16 RJ 6P6C | locale / da `RJ25_Wayconn_MJEA-660X1` | 1, 3, 5 fila lontana dai perni; 2, 4, 6 fila vicina; passo 1,02, file 2,54, perni 2,3 a 12,00 | DS `rj25_wayconn_mjea-660x1_drawing.pdf` |
| J17 LoRa | locale / locale | 1 GND, 2 DIO0, 3 RESET, 4 NSS, 5 SCK, 6 MISO, 7 MOSI, 8 3V3 | spec 01; RIF `WeatherStationV2.pdf` (CN1) |
| J19-J25 morsetti | `Screw_Terminal_01x02` / locale, da Phoenix MKDS 1,5/2-5,08 | 1 = + o IN+ (a sinistra), 2 = - o IN- | DS `phoenix_mkds_1.5_datasheet.pdf`; 17,5 A nominali, passo 5,08 |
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
- Cablaggio di pannello, caricatore, batteria e INA3221: `docs/cablaggio-alimentazione.md`. Sotto i morsetti non c'è piano GND.
- Dopo la saldatura **rifilare i reofori**: quelli di Q1 (TO-220) nel modello 3D scendono fino a circa 9,7 mm sotto la faccia superiore.
- Controlli prima dell'ordine: `docs/PRIMA-DI-ORDINARE.md`.
- BAT_N (negativi di J10, J19, J21, J22, J24 e Q1) è una rete separata: si unisce al GND solo attraverso Q1.
- STEP: X e Y come in `meccanica.yaml` (centri dei fori controllati), ma lo zero di Z è la faccia inferiore: z_step = z + 1,6 circa.
- Lo STEP non contiene prese RJ, F1, DevKit e modulo LoRa (nessun modello 3D): gli ingombri sono in `meccanica.yaml`.
- Stampa `fab/weatherstation_pcb_1a1_montaggio.pdf` al 100%: la linea in alto deve misurare 100,0 mm. Poi appoggiare i pezzi.

## Scelte di progetto
- **J5 e pin 3V3** (D-008 ricontrollata): in entrambi gli schemi, v1.2 e v1.4, J1-1 è sulla rete `ESP_3V3`, lato modulo di J5. Nessun pad VMOD.
  Tra v1.2 e v1.4 cambiano solo R6 (10k -> 3,3k), R7 (0 -> 470) e R29 (4,7k -> 10k).
- **Inversione di polarità**: N-MOSFET IRLZ44N sul ritorno. A 128 mA perde circa 4 mV (0,033 ohm tipici a VGS 3,0 V, letti
  dalla fig. 1; il datasheet garantisce 0,035 ohm solo da 4 V, nei calcoli si usa 0,066), contro 0,2-0,4 V di uno Schottky in serie,
  che non lascerebbe margine all'LDO. I P-MOSFET THT a soglia logica sono rari (NDP6020P risulta fuori produzione).
  Condizione: il negativo batteria non deve toccare il GND del PCB per altre strade; il GND dell'INA3221 arriva solo dal suo cavo RJ.
  Q1 protegge solo il PCB: **non protegge il caricatore** da una batteria invertita, né l'INA3221: sono collegati a monte e possono danneggiarsi.
- **ESD**: due 1N4148 per linea verso alimentazione e GND, più la resistenza serie. Perdita 25 nA (a 20 V). Un TVS da 5 V sulle linee sempre
  alimentate è escluso: SA5.0A può perdere fino a 600 uA. È usato solo su 3V3_SW (D11). La tenuta a una scarica IEC 61000-4-2 non è stata calcolata né provata.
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
| JP5, JP6, JP7 | aperti (default) = la corrente passa nell'INA3221; chiusi = stazione senza INA3221 (canali 1, 2, 3) |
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

**Caduta con batteria a 3,3 V** (serie 0,566 ohm, di cui 0,30 per F1 e 0,10 per i cavi ASSUNTI; MCU 38 mA):

| TX | Corrente | 3V3 tipico | 3V3 peggiore |
|---|---|---|---|
| +13 dBm RFO | 67 mA | 3,21 V | 3,17 V |
| +17 dBm PA_BOOST | 128 mA | 3,14 V | 3,05 V |
| +20 dBm PA_BOOST | 158 mA | 3,10 V | **2,99 V** |

Il minimo dell'ESP32-C6 è 3,0 V. Il firmware limita la potenza a 14 dBm e non trasmette sotto 3,3 V: resta margine.
MCP1700: 158 mA di picco su 250 ammessi; 142 mW a 4,2 V, +13 K se continui. Condensatori: 1 uF ceramico in ingresso e in uscita come da
datasheet (sez. 5.1, 5.2; ESR 0-2 ohm), più 10 uF in ingresso perché il carico supera 100 mA. C4 (220 uF) sta sull'uscita: il datasheet non dà un massimo.

**Potenza (D-036).** Pannello 6 V 4 W: 0,67 A al punto di lavoro, circa 0,73 A in corto, circa 7,5 V a vuoto (8,6 V a freddo) ASSUNTI. Carica fino a 1,2 A.
Piste da 2 mm: 0,25 mohm/mm, 4 A per +10 K (IPC-2221). Cadute sotto 20 mV. Shunt da 100 mohm a 1,2 A: 120 mV su 163,8 di fondo scala.
I morsetti non aggiungono consumo a riposo.

**Riposo a 25 C**: 22 uA tipici, 55 uA nel caso peggiore, limite 80. Il PCB pesa 3-10 uA; il resto è MCU, radio, CN3791 (9-30) e protezione della cella.
Perdita dei condensatori, ingressi INA3221 a VS spenta e protezione della cella sono ASSUNTI.
Reed fermo chiuso: RAIN aggiunge 69 uA e nel caso peggiore si supera il limite. ANEMO non aggiunge nulla nella configurazione di default
(pull-up interno spento in deep sleep); costa 33 uA solo con R10 montata e JP4 su 3V3 fisso.

## Vincoli per firmware e montaggio
- GPIO6 e GPIO7 in alta impedenza prima di abbassare SENS_EN, altrimenti alimentano 3V3_SW dai diodi e dai pull-up.
- Con J5 tolto il CP2102N è spento: GPIO16/TX alto lo alimenterebbe dal pin. Niente console UART0 in campo; stesso discorso per GPIO8 alto (R6).
- INA3221: ogni canale al suo morsetto (J20 = CH3, J23 = CH2, J25 = CH1), IN+ con IN+ e IN- con IN-.
  Invertendoli i segni di corrente si scambiano senza alcun errore, e `ibat` = CH2 - CH1 risulta sbagliata.
- C1, C4 e C17 di serie a bassa perdita.

## Da confermare
| Parte | Cosa controllare |
|-------|------------------|
| J11-J16 | modello reale delle prese RJ, con stampa 1:1 |
| J10 | polarità dei cavi JST già crimpati: misurarla prima di collegare. 1 = +, 2 = - |
| J17 | passo (2,50 o 2,54), ordine dei pin e ingombro del modulo LoRa; GND e 3V3 del cavo v1.0 al tester |
| J19-J25 | morsetti acquistati: passo 5,08, ingombro, altezza |
| Pannello, caricatore | tensione a vuoto, corrente di carica, IN- e BAT- in comune |
| F1 | resistenza a freddo (obiettivo <= 0,3 ohm) e piedinatura del pezzo acquistato |
| Q2, Q3, U2 | piedinatura del produttore effettivamente comprato |
| C1, C4, C7, C17 | diametro e passo del pezzo comprato (footprint: 5 mm / 2,0 e 8 mm / 3,5) |
| U1 | revisione della DevKit dell'utente (schemi verificati: v1.2 e v1.4) |
