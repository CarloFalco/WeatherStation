# Cablaggio di pannello, batteria, INA3221, NTC e antenna

Stato: `progettato`. **Nulla è stato provato su hardware.**
Fonti: `docs/spec/01-elettronica.md`, `hardware/README.md`, `hardware/fab/weatherstation_bom.csv`, D-044, D-045, D-047 ... D-051.
Scheda revisione 3.0, disegnata e in verifica. Si intende la scheda vista dal lato componenti, con le **prese RJ in basso**.

## ⚠️ Pericoli

- **Fusibile da 2 A OBBLIGATORIO** sul filo + della batteria, il più vicino possibile alla cella (D-038, D-050). La scheda non protegge il cavo fra cella e connettore.
- **Batteria solo su J10** (JST XH). Mai sui morsetti a vite.
- **Misura la polarità del cavo della batteria** prima di inserirlo. I cavi già crimpati possono essere al contrario.
- **Mai dare tensione alla radio senza antenna.**
- **La tensione a vuoto del pannello non deve mai superare 28 V**, nemmeno col gelo.
- **Il "-" della batteria NON è il GND della scheda.** Non unirli mai: si scavalcano le protezioni.

## Che cosa si collega

| Connettore | Dove sulla scheda | Cosa | Poli, da sinistra |
|------------|-------------------|------|-------------------|
| J10, JST XH | bordo alto, a sinistra ("BATTERIA") | batteria | **- (pin 2), + (pin 1)**: il + è a destra |
| J26, JST PH | bordo alto, a destra di J10 ("NTC") | sonda NTC sulla cella | senza polarità |
| J20, morsetto a 4 vie | bordo alto, al centro sinistra | fili volanti INA3221 | POW, CH1, CH2, CH3 |
| J19, morsetto a 2 vie | bordo alto, a destra ("PANNELLO max 28V") | pannello solare | + (pin 1), - (pin 2); il "-" è il GND |
| J12, presa RJ | bordo basso, seconda da sinistra | dati e alimentazione INA3221 | pin 2 GND, 3 SCL, 4 SDA, 5 VS (3V3_SW) |
| J27, U.FL | bordo sinistro, a metà | antenna 868 MHz | - |
| J28, SMA (di norma non montata) | bordo sinistro, sotto J27 | antenna, in alternativa | - |

Vale la **scritta** sulla scheda, non la forma della piazzola.

## Come scorre la corrente

```
pannello -> J19 -> caricatore (U3, sulla scheda) -> [CH3] -> POW
batteria <-> J10 <-> [CH2] <-> POW
POW -> [CH1] -> fusibile F1 -> regolatore U2 -> 3V3
```

| Canale | Misura | Campo | Segno |
|--------|--------|-------|-------|
| CH1 | consumo della stazione | `iload` | positivo |
| CH2 | batteria | `ibat`, `vbat` | + carica, - scarica |
| CH3 | corrente data dal caricatore | `ipan` = -CH3 | positivo in carica |

`ipan` è la corrente verso la batteria, non quella del pannello. La tensione del pannello è `vp`, misurata dalla scheda.

## Modulo INA3221 (CJMCU-3221 viola, foto in `docs/INA3221/`)

Si usa **senza modifiche**. Restano gli shunt da 100 mΩ (R100).

### Prima di collegarlo: prova col tester
Modulo **scollegato da tutto**, tester in ohm.
1. Cortocircuita i puntali e annota la loro resistenza.
2. Misura POW-CH1, POW-CH2, POW-CH3.
3. Ogni misura, tolta quella dei puntali, deve essere **circa 0,1 Ω**. Se un tester non distingue 0,1 Ω, controlla almeno la continuità.
4. Se un canale non torna, **non collegare**.

### Fili di potenza (4 fili, almeno 0,5 mm²)

| Pin del modulo | Polo di J20 |
|----------------|-------------|
| POW | POW |
| CH1 | CH1 |
| CH2 | CH2 |
| CH3 | CH3 |

⚠️ I pin **"GND" accanto ai canali (e accanto a POW) NON si collegano.**

### Cavo dati RJ (presa J12)

| Pin RJ | Segnale | Pin del modulo |
|--------|---------|----------------|
| 2 | GND | GND della fila VS/SCL/SDA |
| 3 | SCL | SCL |
| 4 | SDA | SDA |
| 5 | 3V3_SW | VS |

Gli altri pin del modulo non si collegano. La numerazione sulla spina dipende dal cavo: controlla col tester (manuale, fase 3).

## Senza il modulo INA3221

Chiudi **JP5** (POW-CH1), **JP6** (POW-CH2), **JP7** (POW-CH3): sono sotto J20 (JP6 sopra JP5, JP7 a destra di JP6). Usa cappucci da almeno 2 A.
Con il modulo montato i tre restano **aperti**: un cappuccio dimenticato non rompe nulla, ma quel canale legge circa 0.
Senza modulo e senza cappucci la scheda non riceve la batteria.

## Altri ponticelli

| Ponticello | Aperto (normale) | Chiuso |
|------------|------------------|--------|
| JP8 (angolo alto sinistro) | protezione della cella sulla scheda attiva | scavalcata: solo con cella già protetta. La protezione da inversione resta |
| JP9 (a sinistra, a metà) | carica bloccata sotto 0 °C e sopra circa 60 °C | ⚠️ carica sempre permessa: la cella si può caricare sotto zero |

Le piazzole **R50** (sopra la DevKit) e **R51** (a sinistra di U2) restano **vuote**: servono solo per il collaudo. Una 1 k lasciata lì scarica la batteria.

## Sonda NTC (J26)

- NTC da 10 kΩ, B 3977, con connettore JST PH a 2 poli.
- Fissala **a contatto con la cella**, con nastro.
- **Senza NTC (staccata o in corto) la carica resta bloccata.** La stazione va a batteria.
- Soglie calcolate: blocca a circa 1,6 °C, riprende a circa 3,7 °C; blocca sopra circa 60 °C.
- J26 (passo 2,0) e J10 (passo 2,5) non si possono scambiare.

## Batteria (J10) e fusibile

- Connettore volante JST XH (XHP-2 con contatti SXH), filo AWG 22.
- Fusibile 2 A in portafusibile in linea sul filo +.
- Controllo: cavo collegato **solo alla cella**, fusibile inserito. Misura sul connettore volante, senza innestarlo. Il + deve andare al pin 1 di J10, **a destra**.
- Se è al contrario, sposta i contatti nel connettore.

## Antenna

- **J27 (U.FL)** con R48 montata (scelta normale), **oppure J28 (SMA)** con R49. Mai tutte e due.
- Cavetto: da U.FL a SMA da pannello; con J28, da SMA a SMA. Il tipo non è ancora scelto.
- Collega l'antenna **prima** di dare tensione.

## Ordine di collegamento

1. Fusibile della batteria **estratto**, pannello **scollegato o coperto**.
2. Antenna.
3. Modulo INA3221: fili su J20, cavo RJ su J12. Oppure JP5, JP6, JP7.
4. NTC su J26.
5. Fili del pannello su J19 (pannello sempre coperto o staccato dall'altro capo).
6. Controlli col tester: polarità del cavo batteria e del pannello, nessuna continuità fra il "-" di J10 (punto TP6, BAT_N) e il GND (TP4), con POW (TP5) a 0 V.
7. Batteria: innesta J10 e metti il fusibile.
8. **Pannello per ultimo.**

Per scollegare: **prima il pannello**, poi la batteria.
Etichetta ogni filo con nome e segno.

## Che cosa succede se si sbaglia

Ricavato dallo schema e in parte simulato (`hardware/README.md`, "Casi di guasto"). **Niente è stato provato al banco. Non provare questi errori apposta.**

| Errore o guasto | Conseguenza |
|-----------------|-------------|
| Batteria invertita, senza pannello | scheda spenta, circa 2 mA dalla cella |
| Batteria invertita, con pannello | la stazione va solo col sole; circa 2 mA dalla cella |
| Batteria inserita al contrario a pannello attivo | impulso di circa 20 A per pochissimo; la scheda può riavviarsi |
| Batteria raddrizzata al sole | la carica riparte da sola |
| Pannello invertito su J19 | nessuna carica (Q5 aperto) |
| Cavo della batteria sul morsetto PANNELLO | il caricatore non parte (sotto 5,5 V); se invertita, Q5 blocca |
| Pannello senza batteria | stazione alimentata dal sole; POW fra circa 4,0 e 4,2 V (massimo 4,6) |
| Filo POW dell'INA3221 staccato | nessun effetto; protezione attiva |
| Filo CH1 staccato | stazione spenta; la cella si carica |
| Filo CH2 staccato | cella isolata: niente carica; stazione accesa solo col sole |
| Filo CH3 staccato | nessuna carica; stazione a batteria |
| CH3 e CH2 scambiati | i segni delle correnti si scambiano **senza errori**; `ibat` risulta sbagliata |
| NTC staccata o in corto | carica bloccata; al sole i LED D12 e D13 restano spenti |
| Cella sotto circa 2 °C o sopra 60 °C | carica bloccata, anche se era in corso |
| JP9 chiuso | nessun blocco: si può caricare sotto zero |
| Radio accesa senza antenna | **possibile danno al modulo**: nessuna protezione |

Una batteria lasciata invertita si scarica: raddrizzala subito.

## Fili e morsetti

- Morsetti: filo 0,5-1,5 mm² (AWG 20-16), spelatura 7 mm, puntalino se a trefoli, coppia 0,5-0,6 Nm (datasheet Phoenix MKDS 1,5).
- Carica impostata: 0,80 A (0,73-0,88). Picco della scheda: circa 0,16 A.

## Da confermare

- Pannello: tensione a vuoto e di massima potenza. Decide R22.
- Morsetti acquistati (passo 5,08), tipo di antenna, NTC acquistata.
- Modulo INA3221: POW-CHx circa 0,1 Ω.
