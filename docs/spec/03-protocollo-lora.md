# 03 - Protocollo LoRa v2

Punto-punto: 868,1 MHz, BW 125 kHz, SF7, CR 4/5, sync 0x12, preambolo 8, CRC attivo, 14 dBm. Rispettare duty cycle 1% (EU868).

## Telemetria (stazione -> base), JSON compatto, <= 222 byte
`{"type":"data","id":"ws-01","fw":"4.0.0","seq":1,"t":21.4,"rh":63.0,"p":1013.2,"rain":0.6,"ws":3.2,"wg":5.1,"wd":270,"soil":42,"vbat":3.98,"soc":87,"ibat":-5,"ipan":120,"iload":3}`
Unità: t degC; rh %; p hPa; rain mm dall'ultima consegna; ws/wg m/s; wd gradi (0 = Nord, orario); soil %; vbat V; soc %; ibat/ipan/iload mA (ibat positiva = carica).
I campi di un sensore guasto sono assenti. Il test di codifica verifica il caso di lunghezza massima.

## ACK (base -> stazione)
`{"type":"ack","id":"ws-01","seq":1}` inviato circa 50 ms dopo la ricezione.
La stazione apre una finestra di 600 ms, la chiude appena riceve l'ACK valido, ritenta 1 volta con lo stesso `seq`.

Ogni modifica a campi o parametri radio aggiorna questo file e `lib/protocol` nello stesso commit.
