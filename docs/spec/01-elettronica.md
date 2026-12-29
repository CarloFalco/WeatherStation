# 01 - Elettronica (fonte di verità per firmware e PCB)

## Pinout stazione (ESP32-C6-DevKitC-1)
| GPIO | Segnale | Note |
|------|---------|------|
| 0 | SOIL_ADC | ADC1 |
| 1 | RAIN | LP GPIO, sveglia EXT1, attivo basso |
| 2 | BTN_RESET | LP GPIO, sveglia EXT1, attivo basso |
| 3 | ANEMO | LP GPIO, attivo basso, conteggio impulsi |
| 4 | VPAN_ADC | ADC1_CH4, tensione del pannello (D-045). MTMS: allo strapping sceglie solo il fronte SDIO, non usato |
| 6 | I2C_SDA | |
| 7 | I2C_SCL | |
| 10 | SENS_EN | alto = ramo sensori acceso |
| 18 | LORA_NSS | |
| 19 | LORA_MOSI | |
| 20 | LORA_MISO | |
| 21 | LORA_SCK | |
| 22 | LORA_RST | |
| 23 | LORA_DIO0 | |

Liberi: 11 (portarlo a un header di espansione). Da non usare: 5, 8 (LED RGB), 9, 15 (strapping), 12, 13 (USB), 16, 17 (UART).
Prima del PCB il firmware-engineer e il pcb-engineer verificano la tabella sul datasheet ESP32-C6 e sullo schema della scheda (strapping, funzioni LP, hold in deep sleep).

## Header della scheda (dall'alto, pin 1 -> 16)
- J1: 3V3, RST, 4, 5, 6, 7, 0, 1, 8, 10, 11, 2, 3, 5V, GND, NC
- J3: GND, 16, 17, 15, 23, 22, 21, 20, 19, 18, 9, GND, 13, 12, GND, NC
La distanza tra le due file va presa dal disegno meccanico/DXF ufficiale Espressif, salvato in `docs/riferimenti/`.

## Alimentazione
Tutto sul PCB, tranne batteria, pannello e modulo INA3221 (D-044). Il nodo **POW** è il positivo comune:
```
pannello -> morsetto -> caricatore CN3791 (sul PCB) -> [INA CH3] -> POW
batteria <-> J10 (JST XH polarizzato) <-> [INA CH2] <-> POW
POW -> [INA CH1] -> fusibile ripristinabile -> LDO MCP1700-3302E -> 3V3
```
- Batteria SOLO su J10: niente morsetto a vite, il pannello avvitato lì per errore non sarebbe protetto (D-047).
- Morsetti a vite: PANNELLO (+, -), INA3221 (POW, CH1, CH2, CH3). Il modulo resta esterno: fili volanti dai suoi pin POW/CH1/CH2/CH3 al morsetto, VS/SDA/SCL/GND dal cavo RJ (J12).
- Il modulo dell'utente è il CJMCU-3221 viola (`docs/INA3221/`): i tre IN+ sono uniti su POW e ogni canale esce su CHx (IN-). Si usa SENZA modifiche. Da confermare col tester: continuità POW-CHx circa 0,1 ohm su tutti i canali. I pin "GND" accanto ai canali non si collegano.
- Un jumper per canale (POW-CHx) scavalca lo shunt se il modulo non è montato (D-021).
- Caricatore: CN3791 (buck, inseguimento del punto di lavoro, ingresso fino a 28 V). Il TP4056 è escluso: massimo assoluto 8 V, contro 7,5-8,6 V stimati a vuoto del pannello. Corrente di carica e tensione di lavoro si impostano con resistori.
- La batteria invertita non deve causare corti né guasti pericolosi, NEMMENO col pannello collegato e in piena luce.
- Protezione della cella (scarica, sovraccarica, corto) sul PCB, con chip saldabili a mano e jumper di esclusione per le celle già protette. Resta obbligatorio il fusibile da 2 A vicino alla cella (D-038, D-050).
- Blocco della carica con cella sotto 0 °C: NTC sulla cella e comparatore alimentati dal pannello, senza firmware né consumo dalla batteria; NTC scollegata = carica bloccata; jumper di esclusione (D-048).
- NESSUN 5 V sulla scheda (confermato dall'utente): il modulo TPS63020 non serve più.
- VPAN_ADC: partitore 100k/12k (rapporto 9,333) dal positivo del pannello a GPIO4; nessun assorbimento dalla batteria, ingresso protetto fino a 28 V sul pannello.
- La scheda va alimentata sul lato MODULO, escludendo LDO, bridge USB e LED di bordo. La DevKit ha il jumper J5 che separa il modulo dalle periferiche: verificare sullo schema (versione indicata in serigrafia) da che lato di J5 si trova il pin 3V3 di J1. Se è sul lato periferiche, prevedere sul PCB un pad VMOD da collegare al lato modulo di J5.
- Prevedere il jumper JP_PWR (sulla scheda: **JP1**) che scollega l'LDO del PCB: si apre quando si programma via USB (e si rimette J5).
- Condensatori: quelli richiesti dal datasheet dell'LDO + 100-220 uF a bassa perdita vicino al modulo LoRa + 100 nF per ogni alimentazione.

## Ramo sensori commutato (3V3_SW)
Alimenta BME280, AS5600, INA3221 (solo VS), sonda terreno e i pull-up I2C.
Motivo: i moduli breakout hanno pull-up propri; un dispositivo I2C sempre alimentato rialimenterebbe quelli spenti.
Interruttore high-side con BJT a foro passante (in casa: PN2907A + 2N3904/PN2222A):
SENS_EN -10k-> base NPN (100k verso GND); collettore NPN -4k7-> base PNP (10k base-emettitore verso 3V3).
Verificare la piedinatura TO-92 del codice esatto: cambia tra produttori.
LoRa resta sul 3V3 fisso e va in sleep via software.

## Ingressi a impulsi
| Segnale | Pull-up | Filtro |
|---------|---------|--------|
| RAIN | 47k verso 3V3 fisso | 1k in serie + 100 nF |
| ANEMO | interno al GPIO3, attivo SOLO durante la misura; in deep sleep pull-up spento e pull-down interno attivo (D-020). Posizione 100k NON montata, con jumper JP4 per scegliere 3V3 fisso o 3V3_SW | 1k in serie + 10 nF (D-012: 100 nF taglierebbe la frequenza massima) |
| BTN_RESET | 47k verso 3V3 fisso | 100 nF |
Alternative hardware: dove restano due soluzioni valide, il PCB le predispone entrambe con un jumper di scelta (D-021).
SOIL_ADC: 1 Mohm verso GND, così senza sonda la lettura è riconoscibile come assente.
Mai pull-up a 5 V. Protezione ESD sulle linee che escono dal contenitore: un BAV99 (SOT-23) per linea al posto delle coppie di 1N4148 (D-044).

## Connettori RJ (6 posizioni, compatibili con i cavi della scheda v1.0)
| Connettore | 2 | 3 | 4 | 5 |
|------------|---|---|---|---|
| BME280, INA3221, AS5600 | GND | SCL | SDA | 3V3_SW |
| SOIL | GND | SOIL_ADC | - | 3V3_SW |
| RAIN | GND* | GND* | RAIN | - |
| ANEMO | GND* | GND* | ANEMO | - |
Pin 1 e 6 non collegati.
(*) jumper di selezione: GND sul pin 2 (cablaggio v1.0) o sul pin 3 (cavi con i due poli centrali). L'utente sceglie dopo misura col multimetro.
Serigrafare il nome di ogni connettore: sono identici e scambiarli può danneggiare un sensore.

## Modulo LoRa (saldato sul PCB, D-049)
HopeRF RFM95W 868 MHz, 16 x 16 mm, 16 piazzole a mezzo foro sui bordi, passo 2 mm (foto in `docs/SX1276/`, `docs/riferimenti/rfm95w_datasheet.pdf`).
1 GND, 2 MISO, 3 MOSI, 4 SCK, 5 NSS, 6 RESET, 7 DIO5, 8 GND, 9 ANT, 10 GND, 11 DIO3, 12 DIO4, 13 3V3, 14 DIO0, 15 DIO1, 16 DIO2.
Usati: SPI, NSS, RESET, DIO0; gli altri DIO restano liberi. Sostituisce l'header a 8 pin J17.
Antenna: pista a 50 ohm da ANT a un connettore sul PCB; due posizioni alternative (U.FL e SMA) scelte con un resistore da 0 ohm (D-021). Mai trasmettere senza antenna collegata.

## Moduli esterni: controlli da scrivere nel manuale di montaggio
- Rimuovere i LED di alimentazione dai breakout.
- AS5600: configurare il modulo per 3,3 V (su alcuni serve un ponticello).
- Sonda terreno: alimentata a 3,3 V, uscita <= 3,3 V; molte "capacitive v1.2" richiedono un controllo del regolatore.
- INA3221: shunt da verificare (default 100 mOhm); CH1 carico, CH2 batteria, CH3 uscita del caricatore.

## Budget energetico (vincolo SYS-04)
Capacità utile = 80% della nominale. Con 3000 mAh: 2400 / 365 = 6,5 mAh/giorno disponibili.
Obiettivo di progetto <= 5,5 mAh/giorno:
| Voce | Limite |
|------|--------|
| Corrente di riposo totale vista dalla batteria (MCU, LDO, radio, moduli, caricatore) | <= 80 uA (1,9 mAh/g) |
| Energia per ciclo | <= 0,025 mAh (90 mAs) x 144 = 3,6 mAh/g |
`tools/energy_budget.py` calcola il budget da correnti e durate (con fonte per ogni valore), fallisce se SYS-04 non è rispettato.
