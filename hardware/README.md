# hardware/

Schema (e dalla fase 3 PCB) della stazione, KiCad 10. Requisiti: `docs/spec/01-elettronica.md`, `docs/spec/04-pcb.md`.
Stato: **progettato**. ERC e netlist verificati via software; nulla è stato provato su hardware. Il layout non esiste ancora.

## Struttura
| Percorso | Contenuto |
|----------|-----------|
| `weatherstation.kicad_pro`, `.kicad_sch` | progetto e schema (foglio unico A3), **generato**: modificare lo script, non il file |
| `sym-lib-table`, `fp-lib-table` | libreria locale + sole librerie standard usate (ERC indipendente dalla configurazione dell'utente) |
| `lib/` | simboli e footprint locali: DevKitC-1, modulo LoRa, presa RJ, alimentazioni 3V3 / 3V3_SW / VBAT |
| `scripts/` | `build_schema.py` (tutto), `gen_librerie.py`, `gen_schema.py`, `verifica_netlist.py`, `calcoli.py` |
| `datasheet/` | datasheet dei componenti aggiunti in questa fase |
| `fab/` | PDF dello schema, BOM CSV, rapporto ERC |

## Comandi
Dalla radice del repository. Se KiCad non è nel percorso utente predefinito, impostare `KICAD_ROOT`.
```
.venv\Scripts\python.exe hardware\scripts\build_schema.py      # librerie, schema, ERC, netlist, PDF, BOM
.venv\Scripts\python.exe hardware\scripts\verifica_netlist.py  # solo confronto netlist / spec 01
.venv\Scripts\python.exe hardware\scripts\calcoli.py           # numeri riportati sotto
kicad-cli sch erc --severity-all --exit-code-violations hardware\weatherstation.kicad_sch
```
Su questo PC `kicad-cli sch erc` a volte si blocca a CPU ferma, a prescindere dai file: `build_schema.py` lo termina dopo 30 s e riprova.

ERC: 0 errori, 0 warning, nessuna esclusione. I quattro PWR_FLAG (VBAT, 3V3, 3V3_SW, GND) sono necessari perché quelle reti
sono alimentate attraverso fusibile, ponticello, transistor e connettore, che KiCad vede come passivi.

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
| J10 batteria | `Conn_01x02` / JST XH B2B-XH-A | 1 +, 2 - (scelta di progetto) | libreria KiCad, disegno JST non consultato |
| F1 | `Polyfuse` / Bourns MF-RHT100 | non polarizzato | libreria KiCad, datasheet Bourns non scaricabile (403) |

`verifica_netlist.py` controlla inoltre che ogni pin di simbolo abbia la piazzola omonima e che tutti i footprint siano THT.

**RJ e scheda v1.0**: le coordinate dei fori lette in `WeatherStationV2_PCB.pdf` coincidono con il footprint scelto
(passo 1,02; file 2,54; perni a 12,00 e a 2,30 dalla fila vicina; corpo 12,2 x 13,0; stesso ordine del pin 1).
I connettori usati sulla v1.0 dovrebbero quindi entrare; resta il controllo con la stampa 1:1.

**LoRa**: sulla v1.0 il connettore ha passo **2,50** mm (tipo JST XH), non 2,54 come nella spec. Il footprint è a 2,54 con foro 1,2:
sulle estremità lo scarto è 0,14 mm e i fori lo assorbono. Da provare sul pezzo reale.

## Scelte di progetto
- **J5 e pin 3V3** (D-008 ricontrollata): in entrambi gli schemi, v1.2 e v1.4, J1-1 è sulla rete `ESP_3V3`, lato modulo di J5. Nessun pad VMOD.
  JP1 chiuso = J5 tolto. JP1 aperto + J5 montato = alimentazione da USB. Tra v1.2 e v1.4 cambiano solo R6 (10k -> 3,3k), R7 (0 -> 470) e R29 (4,7k -> 10k).
- **Inversione di polarità**: N-MOSFET IRLZ44N sul ritorno. A 128 mA perde al massimo 4 mV (0,035 ohm a VGS 4 V), contro 0,2-0,4 V di uno Schottky in serie,
  che non lascerebbe margine all'LDO. I P-MOSFET THT a soglia logica sono rari (NDP6020P risulta fuori produzione).
  Condizione: il negativo batteria non deve toccare il GND del PCB per altre strade; il GND dell'INA3221 arriva solo dal suo cavo RJ.
- **ESD**: due 1N4148 per linea verso alimentazione e GND, più la resistenza serie. Perdita 25 nA (a 20 V). Un TVS da 5 V sulle linee sempre
  alimentate è escluso: SA5.0A può perdere fino a 600 uA. È usato solo su 3V3_SW (D11). La tenuta a una scarica IEC 61000-4-2 non è stata calcolata né provata.
- **R18-R20 (100k)** su NSS, SCK, MOSI: aggiunta rispetto alla spec, evita ingressi flottanti della radio in deep sleep.
- **Pulsante SW1**: è BTN_RESET (GPIO2), non il reset della DevKit.

## Calcoli (`calcoli.py`)
**Filtro ANEMO.** Il segnale deve salire a 0,75 VDD attraverso 100k: 1,54 ms con 10 nF, 15,4 ms con 100 nF (tolleranze incluse).

| Reed chiuso (quota del giro) | 10 nF | 100 nF |
|---|---|---|
| 20% | 519 Hz, 346 m/s | 52 Hz, 35 m/s |
| 50% | 325 Hz, 216 m/s | 32 Hz, 22 m/s |
| 80% | 130 Hz, 87 m/s | 13 Hz, 9 m/s |

Con 0,667 m/s per Hz, 60 m/s sono 90 Hz: 10 nF basta, 100 nF no. I fronti di salita sono lenti (circa 1 ms tra le soglie):
il firmware deve usare un filtro o un tempo morto per non contare due volte.

**Caduta con batteria a 3,3 V** (serie 0,535 ohm, di cui 0,30 per F1 e 0,10 per i cavi ASSUNTI; MCU 38 mA):

| TX | Corrente | 3V3 tipico | 3V3 peggiore |
|---|---|---|---|
| +13 dBm RFO | 67 mA | 3,22 V | 3,17 V |
| +17 dBm PA_BOOST | 128 mA | 3,14 V | 3,05 V |
| +20 dBm PA_BOOST | 158 mA | 3,10 V | **2,99 V** |

Il minimo dell'ESP32-C6 è 3,0 V: non usare +20 dBm sotto circa 3,4 V di batteria.
MCP1700: 158 mA di picco su 250 ammessi; 142 mW a 4,2 V, +13 K se continui. Condensatori: 1 uF ceramico in ingresso e in uscita come da
datasheet (sez. 5.1, 5.2; ESR 0-2 ohm), più 10 uF in ingresso perché il carico supera 100 mA. C4 (220 uF) sta sull'uscita: il datasheet non dà un massimo.

**Riposo a 25 C**: 22 uA tipici, 54 uA nel caso peggiore, limite 80. Il PCB pesa 3-9 uA; il resto è MCU, radio, CN3791 (9-30) e protezione della cella.
Perdita dei condensatori, ingressi INA3221 a VS spenta e protezione della cella sono ASSUNTI. Un reed fermo chiuso aggiunge 69 uA (RAIN) o 33 uA (ANEMO):
con RAIN chiuso il caso peggiore supera il limite.

## Vincoli per firmware e montaggio
- GPIO6 e GPIO7 in alta impedenza prima di abbassare SENS_EN, altrimenti alimentano 3V3_SW dai diodi e dai pull-up.
- Con J5 tolto il CP2102N è spento: GPIO16/TX alto lo alimenterebbe dal pin. Niente console UART0 in campo; stesso discorso per GPIO8 alto (R6).
- Ponticelli JP2 (RAIN) e JP3 (ANEMO): 1-2 = GND sul pin 2 (cavi v1.0), 2-3 = GND sul pin 3. Scegliere dopo misura col multimetro.
- C4 e C1 di serie a bassa perdita.

## Da confermare
| Parte | Cosa controllare |
|-------|------------------|
| J11-J16 | modello reale delle prese RJ, con stampa 1:1 |
| J17 | passo (2,50 o 2,54), ordine dei pin e ingombro del modulo LoRa |
| F1 | resistenza a freddo (obiettivo <= 0,3 ohm) e piedinatura del pezzo acquistato |
| Q2, Q3, U2 | piedinatura del produttore effettivamente comprato |
| C1, C4, C7 | diametro e passo del pezzo comprato (footprint: 5 mm / 2,0 e 8 mm / 3,5) |
| U1 | revisione della DevKit dell'utente (schemi verificati: v1.2 e v1.4) |
