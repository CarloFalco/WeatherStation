# 04 - PCB (KiCad 10)

## Riferimento
Spostare `docs/WeatherStationV2.pdf` e `WeatherStationV2_PCB.pdf` dal vecchio progetto in `docs/riferimenti/`.
Errori della v1.0 da NON ripetere: pull-up a 5 V sugli ingressi; sensore Hall A3144 sempre alimentato (~4,4 mA); P-MOSFET IRF9540 pilotato a 3,3 V.

## Vincoli
- 2 strati, FR4 1,6 mm, THT e SMD saldabili con lo stagnatore (PRD-02, D-044): piedini accessibili, passivi 0805 o più grandi. Piano di massa su entrambi i lati.
- Regole prudenti per JLCPCB (verificarle sulla pagina delle capacità correnti): piste >= 0,3 mm, alimentazione >= 0,8 mm, isolamento >= 0,25 mm, fori via >= 0,3 mm.
- Fori di fissaggio M3; connettori RJ su uno stesso lato (uscita cavi in basso nel contenitore).
- Porte USB della DevKit accessibili; antenna della DevKit e LoRa senza rame sotto e lontane dalla batteria.
- Dimensione indicativa <= 100 x 100 mm.
- Serigrafia: nome e versione, funzione di ogni connettore e jumper, polarità, pin 1.
- Test point: VBAT, 3V3, 3V3_SW, GND.

## Metodo
1. Schema `.kicad_sch` + librerie locali del progetto per tutto ciò che non è standard.
2. ERC: `kicad-cli sch erc --exit-code-violations`.
3. Piazzamento con script Python di KiCad (`pcbnew`), riproducibile.
4. Sbroglio: esporta DSN con `pcbnew`, Freerouting da riga di comando, reimporta SES. Ritocchi solo via script.
5. DRC: `kicad-cli pcb drc --schematic-parity --exit-code-violations`. Zero errori; ogni warning motivato.
6. Export in `hardware/fab/`: gerber + drill (zip per JLCPCB), BOM CSV, PDF schema, PDF PCB in scala 1:1, STEP.
7. Scrivi `hardware/meccanica.yaml`: sagoma, fori, posizione e ingombro di connettori, USB, antenne, componenti alti. Lo usa il CAD.

## Footprint critici (da_confermare finché l'utente non controlla la stampa 1:1)
Connettori RJ già in possesso dell'utente, distanza file della DevKit, modulo LoRa, portafusibile.
`docs/PRIMA-DI-ORDINARE.md` elenca questi controlli in una checklist.
