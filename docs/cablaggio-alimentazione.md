# Cablaggio di pannello, caricatore, batteria e INA3221

Stato: `progettato`. Fonti: `docs/spec/01-elettronica.md` (Alimentazione), schema `hardware/fab/weatherstation_schema.pdf` (riquadro 8), D-016, D-021, D-036.

Tutti i fili di potenza arrivano ai morsetti a vite sul **bordo alto** della scheda. I collegamenti fra un pezzo e l'altro li fanno le piste:
ogni pezzo va collegato solo al suo morsetto.

## Morsetti, da sinistra a destra

```
      1            2            3            4            5            6            7
  PANNELLO      INA3221     CARICATORE   CARICATORE     INA3221     BATTERIA      INA3221
   SOLARE         CH3        INGRESSO    USCITA BAT       CH2       (o J10)         CH1
   +    -      IN+  IN-      +    -       +    -       IN+  IN-     +    -       IN+  IN-
   |    |       |    |       |    |       |    |        |    |      |    |        |    |
  pannello     canale 3     ingresso      uscita       canale 2     batteria      canale 1
               del modulo   IN+ / IN-   BAT+ / BAT-   del modulo                 del modulo
```

| N. | Rif. | Morsetto | Filo da collegare |
|----|------|----------|-------------------|
| 1 | J19 | + / - | pannello solare + e - |
| 2 | J20 | IN+ / IN- | canale 3 dell'INA3221: IN+3 e IN-3 |
| 3 | J21 | + / - | ingresso del caricatore (lato pannello) + e - |
| 4 | J22 | + / - | uscita del caricatore (lato batteria) BAT+ e BAT- |
| 5 | J23 | IN+ / IN- | canale 2 dell'INA3221: IN+2 e IN-2 |
| 6 | J24 | + / - | batteria + e - (in alternativa al connettore J10) |
| 7 | J25 | IN+ / IN- | canale 1 dell'INA3221: IN+1 e IN-1 |

In più, il cavo RJ dalla presa **J12 "INA3221"** porta al modulo alimentazione e dati (VS, SDA, SCL, GND). Senza quel cavo il modulo non misura.

## Come scorre la corrente

```
 pannello + --> CH3 --> caricatore --> CH2 --+--> batteria +
                                             |
                                             +--> CH1 --> fusibile F1 --> scheda
```

| Canale | Misura |
|--------|--------|
| CH3 | produzione del pannello (`ipan`) |
| CH2 | corrente che esce dal caricatore |
| CH1 | consumo della scheda (`iload`) |

`ibat` = CH2 - CH1: positiva se la batteria si carica, negativa se si scarica (D-028).

## Senza il modulo INA3221
Lascia vuoti i morsetti 2, 5 e 7 e metti un cappuccio su **JP7** (CH3), **JP6** (CH2) e **JP5** (CH1): la stazione funziona, senza misure di energia.
Con il modulo montato i tre ponticelli restano **aperti**: se ne dimentichi uno chiuso non si rompe nulla, ma quel canale legge circa 0.
Usa cappucci da almeno 2 A.

## Regole
- **Fusibile da 3 A OBBLIGATORIO** in un portafusibile sul filo + della batteria, il più vicino possibile alla cella, e cella **con protezione** integrata. Sulla scheda non c'è fusibile fra la batteria e i morsetti (F1 protegge solo ciò che sta dopo CH1): senza, un corto può incendiare fili e piste.
- **Ordine di collegamento**: 1) moduli e fili ai morsetti, con fusibile della batteria estratto e pannello scollegato o coperto; 2) controllo delle polarità col tester; 3) batteria, inserendo il fusibile; 4) pannello per ultimo. Per scollegare: prima il pannello, poi la batteria.
- **Etichetta ogni filo** con nome e segno prima di avvitarlo: i sette morsetti sono uguali e pannello e batteria non vanno mai scambiati.
- **Vale la scritta, non la forma della piazzola**: sui morsetti la piazzola quadrata è il "-" (o IN-), su J10 è il "+".
- **Una sola batteria**: J24 oppure J10, mai due insieme.
- **Negativi**: i morsetti "-" sono collegati fra loro, ma **non** sono il GND della scheda. Non unirli al GND dell'INA3221, delle prese RJ, dei punti di prova o della DevKit: si scavalcherebbe Q1, la protezione da inversione (D-016).
  I negativi di pannello e caricatore sono in comune: usa un caricatore con IN- e BAT- uniti, come i moduli CN3791. Verificalo col tester.
- **IN+ e IN-** non vanno scambiati: il segno della corrente si inverte e non compare nessun errore.
- Sul modulo INA3221 i tre canali devono essere separati fra loro. Shunt da verificare (default 100 mOhm).
- Gli shunt conducono anche con l'INA3221 spento: la carica continua quando la scheda dorme.

## Che cosa succede se si sbaglia
| Errore | Conseguenza |
|--------|-------------|
| **Batteria invertita su J24 o J10** | **PERICOLO: quasi un corto della batteria attraverso il caricatore**, con surriscaldamento possibile. Q1 protegge solo la scheda |
| **Pannello sul morsetto 6 (batteria)** | **la tensione del pannello (7,5-8,6 V stimati) supera il massimo di 6,5 V del regolatore**: regolatore distrutto, forse anche DevKit e radio |
| Batteria sul morsetto 1 (pannello) | non alimenta la scheda; il caricatore può guastarsi |
| Pannello invertito su J19 | caricatore e INA3221 possono guastarsi; la corrente può passare anche dal GND del cavo RJ di J12 |
| Caricatore, ingresso invertito su J21 | la scheda non ne risente; il caricatore può guastarsi |
| Caricatore, uscita invertita su J22 | **corto della batteria attraverso il caricatore**: guasto e surriscaldamento possibili |
| Caricatore, ingresso e uscita scambiati (J21 con J22) | non carica; il caricatore può guastarsi |
| Filo "-" collegato al GND della scheda | tutto sembra funzionare, ma la protezione da inversione non c'è più |

Conseguenze ricavate dallo schema, non provate.

## Fili
- Sezione 0,5-1,5 mm² (AWG 20-16), spelatura 7 mm, puntalino a crimpare se il filo è a trefoli. Coppia di serraggio 0,5-0,6 Nm (datasheet Phoenix MKDS 1,5).
- Correnti previste: pannello circa 0,7 A, carica fino a circa 1,2 A, scheda 0,16 A di picco. Con questi valori lo shunt da 100 mOhm resta sotto il fondo scala (1,64 A).

## Da confermare
- Tensione a vuoto del pannello: stimata circa 7,5 V, fino a 8,6 V col freddo. Limiti: 26 V per l'INA3221, 28 V per il CN3791.
- Corrente di carica impostata sul caricatore e nomi dei suoi morsetti.
- Nomi dei morsetti e separazione dei canali sul modulo INA3221.
- Modello dei morsetti a vite acquistati (passo 5,08 mm).
