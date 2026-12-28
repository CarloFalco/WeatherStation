# 05 - CAD (build123d, Python)

Sorgenti in `cad/src/`, uscite in `cad/out/` (STEP + STL/3MF). Tutte le quote da `config/parametri.yaml`; tolleranze parametriche.

## Parti
Produrre solo quelle con `produci: true`.

### A. Base stazione
Contenitore per PCB, DevKit, modulo LoRa, INA3221, caricatore, batteria; tetto che regge il pannello solare.
Tenuta: coperchio con sovrapposizione a labirinto e sede guarnizione (cordino o TPU), pressacavi o passacavi solo sul fondo, gocciolatoio, sfiato anticondensa protetto, nessuna vite passante dall'alto.
Viti in inserti a caldo M3. Batteria estraibile senza smontare il PCB. Accesso alla USB.
Tetto inclinato (default 45 gradi, orientato a sud), a sbalzo per ombreggiare la base, disaccoppiato termicamente da batteria con intercapedine.
Attacco a palo con fascette o cavallotto. Antenna LoRa verticale, lontana da metallo e da filamenti caricati carbonio.

### B. Pluviometro a basculante (solo se produci: true)
Imbuto con filtro foglie, basculante, magnete, reed GPS14A (2,7 x 14 mm), viti di taratura, livella. mm/impulso calcolati e scritti nel manuale.

### C. Direzione vento
Banderuola bilanciata, albero su due cuscinetti, magnete diametrale centrato sull'AS5600 (traferro dal datasheet), tettuccio di tenuta a labirinto, riferimento "Nord" sul corpo.

### D. Velocità vento
Rotore a 3 coppe, due cuscinetti, magnete su rotore e reed GPS14A fisso. Il reed è fragile: sede che non lo stringe e non lo piega. Bilanciamento e impulsi per giro documentati. C e D possono condividere un braccio.

### E. Temperatura e umidità
Schermo solare a piatti ventilato per il modulo BME280, separato dalla base per non leggerne il calore.

### F. Sonda terreno
Cappuccio che protegge elettronica e connettore della sonda, lasciando libera la parte sensibile; pressacavo e linea di massimo interramento.

## Materiali
ASA per tutto ciò che sta al sole; PETG per parti interne; nylon-CF solo per bracci o alberi soggetti a sforzo, mai vicino alle antenne. ABS solo se riparato dai raggi UV.

## Verifiche automatiche (`cad/check.py`, devono passare)
- Solidi validi e mesh chiuse; ogni pezzo entra nel volume di stampa.
- Nessuna interferenza in assieme, incluso lo STEP del PCB e gli ingombri di `meccanica.yaml`.
- Spessore pareti >= 2 mm sulle parti esterne; gioco delle parti mobili verificato su tutta la rotazione.
- Render PNG di assieme e sezioni in `cad/out/render/`, da guardare prima di dichiarare il pezzo finito.
- `cad/STAMPA.md`: per ogni pezzo materiale, orientamento, supporti, pareti, riempimento, quantità; lista viteria, cuscinetti, magneti.
