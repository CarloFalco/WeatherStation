# WeatherStation — stazione meteo LoRa ESP32-C6

Stazione a batteria (ESP32-C6-DevKitC-1 + SX1276) + ricevitore base LoRa->MQTT + PCB KiCad + parti stampate in 3D.
Questo repository riparte da zero. Il vecchio progetto ESP32-S3 è archiviato: NON copiarne il codice.

## Fonti di verità (in ordine di precedenza)
1. `docs/spec/00-requisiti.md`
2. `config/parametri.yaml` (misure e modelli: li modifica l'utente)
3. `docs/spec/01..06`
In caso di conflitto tra le fonti: fermati e chiedi.

## Come lavori
- Tu sei l'ORCHESTRATORE: pianifichi, deleghi ai subagenti in `.claude/agents/`, integri, fai commit e release.
- Stato in `docs/STATO.md`: leggilo all'inizio di ogni sessione, aggiornalo dopo ogni task. Deve bastare per riprendere da zero contesto.
- Procedi senza chiedere conferme. Interrompi l'utente SOLO se: (a) un requisito va cambiato o è contraddittorio, (b) un requisito è irrealizzabile, (c) mancano credenziali/strumenti che non puoi installare nel progetto.
- Per ogni altra scelta: decidi, registra in `docs/decisioni.md`, continua.
- Un parametro `da_confermare: true` non blocca: usa il valore di default ed elencalo in `docs/STATO.md`.

## Regole non negoziabili
- Mai dichiarare verificato ciò che non hai eseguito. Stati ammessi: `progettato`, `verificato-software`, `validato-hardware` (solo l'utente).
- Mai inventare pinout, quote o footprint: cita datasheet/disegno in `docs/riferimenti/`. Se non lo trovi, rendilo un parametro `da_confermare`.
- Niente flash (`pio run -t upload`), niente ordini, niente invio file a JLCPCB: li fa l'utente.
- Niente `git push --force`, niente cancellazione di tag o branch.
- Segreti solo in file ignorati da git, con un `*.example` versionato.
