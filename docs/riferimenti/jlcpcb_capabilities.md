# JLCPCB - capacità PCB rigido, 2 strati FR4 1,6 mm

- Fonte: https://jlcpcb.com/capabilities/pcb-capabilities
- Data consultazione: 2026-12-28
- La pagina NON riporta una data di ultimo aggiornamento (solo copyright 2026 e un cenno a un upgrade LDI di giugno 2025).
- Estrazione fatta con WebFetch (riassunto automatico della pagina): rileggere la pagina ufficiale prima dell'ordine per i valori che il progetto usa al limite.

| Parametro | Valore JLCPCB | Regola prudente in docs/spec/04-pcb.md |
|-----------|---------------|----------------------------------------|
| Larghezza pista / isolamento minimi (rame 1 oz) | 0,10 / 0,10 mm (4/4 mil) | piste >= 0,3 mm, isolamento >= 0,25 mm (ok, molto sopra il minimo) |
| Distanza pad-pista minima (1 oz) | 0,1 mm | - |
| Distanza minima pad SMD-pad SMD, reti diverse | 0,15 mm | - |
| Foro via minimo | 0,15 mm (0,1 mm solo spessore <= 1 mm, con ENIG/OSP) | via >= 0,3 mm (ok) |
| Diametro via minimo (pad) | 0,25 mm (0,2 mm solo spessore <= 1 mm) | - |
| Regola via: diametro pad vs foro | pad >= foro + 0,1 mm (preferito +0,15 mm) | - |
| Foro PTH (trapano) minimo | 0,15 mm | - |
| Foro massimo | 6,3 mm (oltre: fresato da foro più piccolo) | - |
| Anello PTH, rame 1 oz | raccomandato 0,25 mm; minimo assoluto 0,18 mm | - |
| Anello PTH, rame 2 oz | >= 0,254 mm | - |
| Anello pad NPTH | >= 0,45 mm (raccomandato) | - |
| Rame dal bordo (fresatura) | >= 0,2 mm | - |
| Rame dal bordo (V-cut) | >= 0,4 mm | - |
| Rame dal bordo (mouse-bite) | >= 0,2 mm | - |
| Distanza foro-foro, via | 0,2 mm | - |
| Distanza foro-foro, pad (componente) | 0,45 mm | - |
| Foro NPTH minimo | 0,50 mm | - |
| Tolleranza foro PTH | +0,13 / -0,08 mm | - |
| Tolleranza NPTH | non indicata per fori tondi (slot non placcati +/-0,2 mm) | - |
| Tolleranza posizione foro | +/-0,075 mm | - |
| Dimensione scheda | min 3 x 3 mm; max 670 x 600 mm (2 strati FR4, >= 0,8 mm) | <= 100 x 100 mm (ok) |
| Spessori FR4 | 0,4 / 0,6 / 0,8 / 1,0 / 1,2 / 1,6 / 2,0 mm | 1,6 mm (ok) |
| Rame esterno, 2 strati | 1 / 2 / 2,5 / 3,5 / 4,5 oz | - |
| Serigrafia: linea minima | >= 0,15 mm | - |
| Serigrafia: altezza testo minima | 1,0 mm | - |
| Serigrafia: distanza dal pad | 0,15 mm | - |
| Ponte di solder mask (1 oz) | 0,10 mm (verde, rosso, giallo, blu, viola); 0,13 mm (nero, bianco) | - |
| Distanza apertura solder mask - piste vicine | consigliato >= 0,09 mm | - |

Incongruenze segnalate dalla pagina stessa: spessore 0,4-4,5 mm in tabella ma 0,4-3,2 mm nelle FAQ; dimensione massima 2 strati 670 x 600 mm in tabella, 1020 x 600 mm in una nota.

Esito sul confronto con la spec 04: tutte le regole prudenti (piste 0,3, isolamento 0,25, via 0,3) sono entro i limiti JLCPCB. Per il THT con foro componente: foro = piedino + gioco, anello PTH raccomandato >= 0,25 mm.
