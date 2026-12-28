# 03 - Protocollo LoRa v2

Punto-punto: 868,1 MHz, BW 125 kHz, SF7, CR 4/5, sync 0x12, preambolo 8, CRC attivo, 14 dBm. Rispettare duty cycle 1% (EU868).

## Telemetria (stazione -> base), JSON compatto, <= 235 byte
`{"type":"data","id":"ws-01","fw":"4.0.0","seq":1,"t":21.4,"rh":63.0,"p":1013.2,"rain":0.60,"rc":1234,"ws":3.2,"wg":5.1,"wd":270,"soil":42,"vbat":3.98,"soc":87,"ibat":-5,"ipan":120,"iload":3}`
Unità: t degC; rh %; p hPa; rain mm dall'ultima consegna confermata, due decimali; rc impulsi di pioggia cumulativi (intero 0-65535, poi riparte da 0); ws/wg m/s; wd gradi (0 = Nord, orario); soil %; vbat V; soc %; ibat/ipan/iload mA (ibat positiva = carica).
`ibat` = corrente del caricatore (INA CH2) - corrente del carico (INA CH1); assente se manca uno dei due canali (D-028).
`id`: 1-12 caratteri `A-Z a-z 0-9 - _`. `fw`: 1-14 caratteri. Con ogni campo alla massima lunghezza il frame è di 233 byte (D-029).
I campi di un sensore guasto sono assenti. Il test di codifica verifica il caso di lunghezza massima.

### Pioggia senza doppio conteggio (D-027)
Se si perdono entrambi gli ACK la stazione rimanda la stessa pioggia, con un nuovo `seq`, insieme a quella nuova.
La base conosce l'`rc` del frame precedente e calcola gli impulsi nuovi `d = (rc - rc_prec) mod 65536`:
- `d = 0`: nessuna pioggia nuova;
- altrimenti la pioggia nuova è `rain` (consegna precedente confermata) oppure `rain - rain_prec` (non confermata): vale quella
  compatibile con `d` impulsi. I mm per impulso sono tarati sulla stazione e non viaggiano nel frame: la base li ricava dai frame ricevuti.
- La base usa `rain` se non conosce l'`rc` precedente, se `rc` manca o se la stazione è ripartita (`seq` non crescente, o `d` incompatibile con `rain`).

## ACK (base -> stazione)
`{"type":"ack","id":"ws-01","seq":1}` inviato circa 50 ms dopo la ricezione.
La stazione apre una finestra di 600 ms, la chiude appena riceve l'ACK valido, ritenta 1 volta con lo stesso `seq`.

Ogni modifica a campi o parametri radio aggiorna questo file e `lib/protocol` nello stesso commit.
