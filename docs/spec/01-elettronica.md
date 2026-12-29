# 01 - Elettronica (fonte di verità per firmware e PCB)

## Pinout stazione (ESP32-C6-DevKitC-1)
| GPIO | Segnale | Note |
|------|---------|------|
| 0 | SOIL_ADC | ADC1 |
| 1 | RAIN | LP GPIO, sveglia EXT1, attivo basso |
| 2 | BTN_RESET | LP GPIO, sveglia EXT1, attivo basso |
| 3 | ANEMO | LP GPIO, attivo basso, conteggio impulsi |
| 6 | I2C_SDA | |
| 7 | I2C_SCL | |
| 10 | SENS_EN | alto = ramo sensori acceso |
| 18 | LORA_NSS | |
| 19 | LORA_MOSI | |
| 20 | LORA_MISO | |
| 21 | LORA_SCK | |
| 22 | LORA_RST | |
| 23 | LORA_DIO0 | |

Liberi: 11 (portarlo a un header di espansione). Da non usare: 4, 5, 8 (LED RGB), 9, 15 (strapping), 12, 13 (USB), 16, 17 (UART).
Prima del PCB il firmware-engineer e il pcb-engineer verificano la tabella sul datasheet ESP32-C6 e sullo schema della scheda (strapping, funzioni LP, hold in deep sleep).

## Header della scheda (dall'alto, pin 1 -> 16)
- J1: 3V3, RST, 4, 5, 6, 7, 0, 1, 8, 10, 11, 2, 3, 5V, GND, NC
- J3: GND, 16, 17, 15, 23, 22, 21, 20, 19, 18, 9, GND, 13, 12, GND, NC
La distanza tra le due file va presa dal disegno meccanico/DXF ufficiale Espressif, salvato in `docs/riferimenti/`.

## Alimentazione
Catena: pannello -> [INA CH3] -> caricabatterie solare 1S (modulo esterno) -> [INA CH2] -> batteria;
uscita batteria -> [INA CH1] -> connettore VBAT del PCB -> fusibile ripristinabile -> LDO MCP1700-3302E (TO-92) -> 3V3.
- Tutti i cavi di potenza arrivano a morsetti a vite sul PCB (D-036): PANNELLO, CARICATORE (ingresso e uscita batteria), BATTERIA, INA3221 (CH1, CH2, CH3, ciascuno IN+ e IN-). La catena sopra si chiude con le piste; il modulo INA3221 resta esterno e il suo cavo RJ (J12) porta solo VS, SDA, SCL, GND.
- I negativi di pannello, caricatore e batteria stanno sulla rete del negativo batteria, a monte della protezione da inversione, MAI sul GND del PCB (D-016).
- La batteria ha anche il connettore polarizzato J10, in alternativa al morsetto. Un jumper per canale scavalca lo shunt se l'INA3221 non è montato (D-021).
- NESSUN boost a 5 V: nessun componente del progetto lo richiede.
- Protezione da inversione di polarità con perdita minima (connettore polarizzato obbligatorio).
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
Mai pull-up a 5 V. Protezione ESD a foro passante sulle linee che escono dal contenitore.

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

## Modulo LoRa (header 8 pin, passo 2,54, stesso ordine della v1.0)
1 GND, 2 DIO0, 3 RESET, 4 NSS, 5 SCK, 6 MISO, 7 MOSI, 8 3V3.

## Moduli esterni: controlli da scrivere nel manuale di montaggio
- Rimuovere i LED di alimentazione dai breakout.
- AS5600: configurare il modulo per 3,3 V (su alcuni serve un ponticello).
- Sonda terreno: alimentata a 3,3 V, uscita <= 3,3 V; molte "capacitive v1.2" richiedono un controllo del regolatore.
- INA3221: shunt da verificare (default 100 mOhm); CH1 carico, CH2 batteria, CH3 pannello.

## Budget energetico (vincolo SYS-04)
Capacità utile = 80% della nominale. Con 3000 mAh: 2400 / 365 = 6,5 mAh/giorno disponibili.
Obiettivo di progetto <= 5,5 mAh/giorno:
| Voce | Limite |
|------|--------|
| Corrente di riposo totale vista dalla batteria (MCU, LDO, radio, moduli, caricatore) | <= 80 uA (1,9 mAh/g) |
| Energia per ciclo | <= 0,025 mAh (90 mAs) x 144 = 3,6 mAh/g |
`tools/energy_budget.py` calcola il budget da correnti e durate (con fonte per ogni valore), fallisce se SYS-04 non è rispettato.
