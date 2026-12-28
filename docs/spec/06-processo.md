# 06 - Processo, agenti, git, release

## Struttura del repository
`firmware/ hardware/ cad/ config/ docs/ tools/ scripts/ .claude/`

## Agenti
| Agente | Possiede | Consegna |
|--------|----------|----------|
| firmware-engineer | firmware/, tools/, scripts/ | codice, test, budget energetico |
| pcb-engineer | hardware/ | schema, PCB, gerber, meccanica.yaml |
| cad-engineer | cad/ | parti, render, STAMPA.md |
| verificatore | nulla (sola lettura) | rapporto PASS/FAIL per requisito |
Un agente scrive solo nelle proprie cartelle. Modifiche alle interfacce (pinout, connettori, protocollo) passano dall'orchestratore, che aggiorna la spec e avvisa gli altri.
Ogni delega contiene: obiettivo, file da leggere, file da produrre, criteri di accettazione.

## Fasi (ognuna chiusa da verificatore PASS)
| Fase | Contenuto | Tag |
|------|-----------|-----|
| 0 | Archiviazione, scaffold, verifica strumenti, riferimenti e datasheet, budget energetico preliminare | v4.0.0-alpha.1 |
| 1 | Schema elettrico + pinout confermato | v4.0.0-alpha.2 |
| 2 | Firmware stazione e base (in parallelo alla fase 3) | v4.0.0-alpha.3 |
| 3 | PCB sbrogliato, export di fabbricazione, meccanica.yaml | v4.0.0-alpha.4 |
| 4 | CAD sensori (in parallelo alla 3) e base (dopo la 3) | v4.0.0-alpha.5 |
| 5 | Integrazione, manuale di montaggio e collaudo, revisione finale | v4.0.0-rc.1 |
`v4.0.0` solo dopo che l'utente scrive che il collaudo hardware è passato.

## Fase 0: archiviazione (prima di toccare file)
1. `git tag archive/esp32-s3-v3.0.0-alpha.5` e `git branch legacy/esp32-s3` sul main attuale.
2. Push di entrambi e verifica con `git ls-remote`. Se fallisce, fermati.
3. Solo dopo, su main: rimuovi i vecchi file, compresi i vecchi `.claude/commands/`. Da CONSERVARE: `CLAUDE.md`, `PREREQUISITI.md`, `config/parametri.yaml`, `docs/spec/`, `.claude/agents/`, `.claude/commands/avvia.md`, `.claude/settings.json`, i due PDF (spostati in `docs/riferimenti/`) e lo storico git.

## Git e release
- Branch `feat/<area>-<tema>`, Conventional Commits in inglese, merge su main solo con controlli verdi.
- Un tag per fase; GitHub Release con `gh`, marcata **pre-release**, con binari, zip gerber, STL/3MF, note e limiti noti.
- CHANGELOG.md e `docs/progress/fase-N.md` (fatto, decisioni con motivo, cose non verificate).

## Definizione di finito
Ogni requisito di 00 è in `docs/tracciabilita.md` con file che lo realizza, prova eseguita e stato.
I requisiti di tipo U restano aperti, con la procedura di collaudo in `docs/collaudo.md` (inclusa misura della corrente di riposo).
