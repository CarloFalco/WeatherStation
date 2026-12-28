# Cablaggio di pannello, batteria e INA3221

> **In revisione (D-036)**: i collegamenti qui sotto passeranno da morsetti a vite sul PCB. Lo schema elettrico resta lo stesso; questo file sarà aggiornato con i nomi dei morsetti.

Stato: `progettato`. Fonti: `docs/spec/01-elettronica.md` (Alimentazione), `hardware/README.md`.

Il pannello **non si collega al PCB**: va al caricatore, passando per l'INA3221. Al PCB arriva solo l'uscita della batteria, su J10.
L'INA3221 misura la corrente sul filo **positivo**: ogni canale si inserisce in serie, entrando da IN+ e uscendo da IN-.

```
 PANNELLO (+) --> [IN+ CH3 IN-] --> IN+  CARICATORE  BAT+ --> [IN+ CH2 IN-] --+--> BATTERIA (+)
                                                                              |
                                                                              +--> [IN+ CH1 IN-] --> J10 pin 1 (+) PCB

 PANNELLO (-) ----> IN-  CARICATORE  BAT- ----+---- BATTERIA (-)
                                              |
                                              +---- J10 pin 2 (-) PCB

 J12 "INA3221" (cavo RJ) ----> VS, SDA, SCL, GND del modulo INA3221   (solo alimentazione del chip e dati)
```

| Canale | Da (IN+) | A (IN-) | Misura |
|--------|----------|---------|--------|
| CH3 | pannello + | ingresso + del caricatore | produzione del pannello (`ipan`) |
| CH2 | uscita BAT+ del caricatore | batteria + | corrente di carica |
| CH1 | batteria + | J10 pin 1 | consumo della scheda (`iload`) |

`ibat` = CH2 - CH1: positiva se la batteria si carica, negativa se si scarica (D-028).

## Regole
- **Verso**: IN+ sempre a monte. Se un canale è invertito il segno cambia e non compare nessun errore.
- **Negativi**: pannello, caricatore, batteria e J10 pin 2 si uniscono fuori dal PCB. Non collegarli al GND dell'INA3221 né ad altri GND del PCB: si scavalcherebbe Q1, la protezione da inversione (D-016). Il GND dell'INA3221 arriva solo dal cavo RJ.
- Non collegare insieme i tre canali: controllare col tester che sul modulo i morsetti dei canali siano separati. Shunt da verificare (default 100 mOhm).
- Gli shunt conducono anche con l'INA3221 spento: carica e alimentazione non si interrompono quando la scheda dorme.
- La batteria si collega per ultima, dopo aver controllato la polarità di J10 col tester. Q1 protegge solo il PCB: una batteria invertita può danneggiare caricatore e INA3221.
- Nomi dei morsetti sul modulo INA3221 e sul caricatore: `da_confermare`, dipendono dai modelli acquistati.
