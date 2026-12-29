# 03 - Protocollo LoRa v2

Punto-punto: 868,1 MHz, BW 125 kHz, SF7, CR 4/5, sync 0x12, preambolo 8, CRC attivo, 14 dBm. Rispettare duty cycle 1% (EU868).

## Telemetria (stazione -> base), JSON compatto, <= 255 byte (massimo dell'SX1276)
`{"type":"data","id":"ws-01","fw":"4.0.0","seq":1,"t":21.4,"rh":63.0,"p":1013.2,"rain":0.60,"rc":1234,"rk":0.4743,"ws":3.2,"wg":5.1,"wd":270,"soil":42,"vbat":3.98,"soc":87,"ibat":-5,"ipan":120,"iload":3,"vp":62}`
Unità: t degC; rh %; p hPa; rain mm dall'ultima consegna confermata, due decimali; rc impulsi di pioggia cumulativi (intero 0-65535, poi riparte da 0); rk mm per impulso tarati sulla stazione, quattro decimali (0,01-10); ws/wg m/s; wd gradi (0 = Nord, orario); soil %; vbat V; soc %; ibat/ipan/iload mA (ibat positiva = carica); vp tensione del pannello in decimi di volt, intero 0-286.
`ibat` = INA CH2; `iload` = INA CH1; `ipan` = -INA CH3, cioè la corrente di carica all'uscita del caricatore (sul lato batteria, non quella del pannello). Vedi D-045.
`id`: 1-12 caratteri `A-Z a-z 0-9 - _`. `fw`: 1-14 caratteri. Con ogni campo alla massima lunghezza il frame è di 255 byte (D-029, D-032, D-045).
I campi di un sensore guasto sono assenti. Il test di codifica verifica il caso di lunghezza massima.

### Pioggia senza doppio conteggio (D-027, D-032)
Se si perdono gli ACK la stazione rimanda la stessa pioggia, con un nuovo `seq`, insieme a quella nuova.
Pioggia nuova sulla base = `d` x `rk`, con `d = (rc - rc_prec) mod 65536`.
- La base usa `rain` solo se non conosce l'`rc` precedente, se `rc` o `rk` mancano, o se la stazione ha perso i contatori:
  `seq` non crescente, oppure `d` x `rk` maggiore di `rain`.
- Un contatto che rimbalza di continuo rende ignota la pioggia del periodo: quegli impulsi si scartano, `rc` non avanza e `rain` manca.
  La base non conclude nulla da quel frame: la stazione rimanda la pioggia in sospeso con il primo frame completo.
- Dopo una perdita di alimentazione la stazione riparte con `seq` = 1 e `rc` casuale, così la base riconosce il riavvio.
- `rain` arriva al massimo a 999,99 mm. Se la pioggia in sospeso è di più, `rain` e `rc` coprono solo gli impulsi rappresentabili
  e il resto va nei frame successivi.

## ACK (base -> stazione)
`{"type":"ack","id":"ws-01","seq":1}` inviato circa 50 ms dopo la ricezione.
La stazione apre una finestra di 600 ms, la chiude appena riceve l'ACK valido, ritenta 1 volta con lo stesso `seq`.

Ogni modifica a campi o parametri radio aggiorna questo file e `lib/protocol` nello stesso commit.
