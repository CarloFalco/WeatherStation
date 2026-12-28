# Stampa e montaggio (parti sensori)

Stato: **progettato / verificato-software** (`python cad/check.py`). Nessun pezzo è stato stampato o provato.
Base stazione (parte A): non ancora progettata (serve `hardware/meccanica.yaml`). Pluviometro: `produci: false`.

STL/3MF in `cad/out/` sono già orientati come da tabella (faccia di appoggio a z = 0).
Base comune: ugello 0,4, strato 0,2 mm, 4 perimetri, 5 strati sopra/sotto. ASA con piano caldo, camera chiusa e brim sui pezzi alti.

## Pezzi

| Pezzo | Qtà | Materiale | Appoggio sul piatto | Supporti | Riempimento | Note |
|-------|-----|-----------|---------------------|----------|-------------|------|
| `corpo_sensore` | 2 | ASA | capovolto (piano superiore in basso) | no (brevi ponti) | 40% | uguale per direzione e velocità |
| `collare_labirinto` | 2 | ASA | capovolto (linguetta in alto) | no | 100% | si incolla sul corpo |
| `coperchio_as5600` | 1 | ASA | faccia esterna in basso | no (ponti sulle lamature) | 40% | direzione |
| `coperchio_cieco` | 1 | ASA | faccia esterna in basso | no | 40% | velocità |
| `portamagnete` | 1 | ASA | sede magnete in basso | no | 100% | |
| `distanziale_anelli` | 2 | ASA | in piedi | no | 100% | fra gli anelli interni dei cuscinetti |
| `distanziale_dado` | 4 | ASA | di piatto | no | 100% | fra dado e anello interno |
| `mozzo_banderuola` | 1 | ASA | capovolto | no | **100%** | entra nel bilanciamento |
| `banderuola_coda` | 1 | ASA | in piedi, pinna verticale | no; brim | **100%** | entra nel bilanciamento |
| `banderuola_naso` | 1 | ASA | di piatto | no | **100%** | entra nel bilanciamento |
| `mozzo_rotore` | 1 | ASA | capovolto | no | **100%** | |
| `braccio_coppa` | 3 | ASA | bordo coppa e braccio in basso | di norma no; interni solo se la cima della coppa cede | **100%** | stampare i 3 insieme, stesso filamento |
| `fermareed` | 1 | ASA | di piatto | no | 100% | |
| `braccio` | 2 | ASA | faccia inferiore (canale cavo sul piatto) | no | 40%, 5 perimetri | 212 x 72 mm |
| `cavallotto_palo` | 3 | ASA | in piedi | no | 60% | 2 per i bracci, 1 per la staffa schermo |
| `schermo_tetto` | 1 | ASA bianco | capovolto | no | 100% | |
| `schermo_piatto` | 5 | ASA bianco | capovolto | no | 100% | |
| `schermo_base` | 1 | ASA | di piatto, colonna in alto | no | 100% | |
| `staffa_schermo` | 1 | ASA | di piatto | no | 40%, 5 perimetri | |
| `sonda_cappuccio` | 1 | ASA | capovolto (cima sul piatto) | no | 100% | pareti piene per la tenuta |
| `sonda_mezzo_tappo` | 2 | PETG | di piatto | no | 100% | |

Il nylon-CF non serve: nessun pezzo è abbastanza sollecitato.

## Componenti da comprare

| Componente | Qtà | Uso |
|------------|-----|-----|
| Cuscinetto 608ZZ (8x22x7) | 4 | scelto perché è il più reperibile; ZZ e non 2RS per l'attrito di spunto (la tenuta la fa il labirinto) |
| Barra filettata M8 A2 | 2 spezzoni: 60 mm (direzione), 56 mm (velocità) | inox A2: non arrugginisce e disturba poco il magnete |
| Dado M8 A2 (ISO 4032) | 4 + 1 contrappeso | |
| Dado cieco M8 A2 (DIN 1587) + rondella EPDM 8x17x1 | 2 + 2 | tenuta sopra il mozzo |
| Vite M8x25 A2 (ISO 4017) | 1 | contrappeso banderuola |
| Magnete **diametrale** 6x2,5 mm | 1 | AS5600 |
| Magnete cilindrico N35 4x10 mm (assiale) | 2 | anemometro, incollati coricati |
| Reed GPS14A 2,7x14 mm | 1 | |
| Modulo AS5600, modulo BME280, sonda capacitiva v1.2 | 1+1+1 | |
| Inserto a caldo M3 (corto, <= 5,7 mm) | 6 | corpo sensore |
| Vite M3x8 A2 (ISO 4762) | 6 coperchi + 2 banderuola + 3 coppe = 11 | |
| Vite autofilettante M2.5x6 + rondella DIN 9021 M2.5 | 2 + 2 | modulo AS5600 |
| Vite autofilettante M2.5x5 | 2 | fermareed |
| Vite M5x70 A2 + dado M5 | 12 + 12 | 3 attacchi a palo |
| Vite M4x20 A2 + dado M4 | 2 + 2 | collari dei bracci |
| Inserto a caldo M4 | 3 | tetto schermo |
| Barra filettata M4 A2 da 86 mm, dado M4, rondella | 3 + 3 + 3 | tiranti schermo |
| Pressacavo PG7 (cavo 3-6,5 mm) | 1 | sonda |
| Silicone neutro (non acetico), frenafiletti, cianoacrilato | - | |

## Montaggio

Corpo sensore (direzione e velocità):
1. Piantare i 3 inserti M3 nelle borchie dal basso. Incollare `collare_labirinto` nella sede sul piano.
2. Solo velocità: appoggiare il reed nella sede (corpo capovolto), piegare i reofori a non meno di 3 mm dal corpo del reed tenendoli con una pinza, far uscire i fili dalle asole del `fermareed`, una goccia di silicone, avvitare il fermareed. Il reed non va stretto né forzato.
3. Infilare il cuscinetto alto nella sede dall'alto (premere solo sull'anello esterno).
4. Barra nel mozzo, dado M8 nella sede esagonale (sotto), poi un `distanziale_dado`. Infilare la barra dall'alto nel cuscinetto alto. Da sotto: `distanziale_anelli`, cuscinetto basso (spinto nella sua sede), l'altro `distanziale_dado`, dado M8 inferiore. Frenafiletti, stringere senza precaricare: deve girare libero.
5. Sopra il mozzo: rondella EPDM e dado cieco.
6. Direzione: magnete incollato nel `portamagnete`, portamagnete incollato in fondo alla barra, a battuta sul dado. Fissare il modulo AS5600 sul coperchio (chip rivolto in su), configurato a 3,3 V, LED rimosso; centrare il chip sull'asse prima di stringere.
7. Posare il cavo nell'intaglio, chiudere il coperchio con 3 M3x8, sigillare l'intaglio col silicone. Il foro di scolo resta aperto e in basso.
8. Controllare col registro AGC dell'AS5600 il traferro (nominale 1,5 mm).

Banderuola: coda e naso nelle sedi opposte del mozzo (M3x8 dall'alto); vite M8x25 dall'alto nel boss del naso, dado sotto. Se non resta in equilibrio con l'asse orizzontale, aggiungere rondelle M8 larghe sotto il boss.
Anemometro: incollare i due magneti nelle sedi a 180 gradi, poi i 3 bracci coppa (M3x8 dall'alto); le coppe aprono tutte nello stesso verso.

Su palo: direzione e velocità su due `braccio` separati, da parti opposte e ad altezze diverse (almeno 150 mm), banderuola preferibilmente in alto. Il corpo scorre nel collare: ruotarlo finché la freccia "N" incisa punta a nord, poi stringere la M4. Lo zero angolare si calibra via software (naso della banderuola allineato alla N). Il palo deve essere verticale.

Schermo: modulo BME280 nelle guide della base dall'alto (pin in basso), cavo nell'asola; inserti M4 nel tetto; tiranti nel tetto, poi 5 piatti (distanziali verso il basso), base, staffa, rondelle e dadi sotto.

Sonda: passare il cavo nel pressacavo (crimpare il plug RJ dopo), collegare il connettore alla sonda, infilare la sonda dal basso, inserire i due mezzi tappi ai lati del PCB, sigillare tutto il fondo col silicone, serrare il pressacavo. Interrare al massimo fino alla linea incisa (10 mm sopra il bordo del cappuccio).

## Anemometro: relazione impulsi - velocità

2 magneti a 180 gradi: 2 impulsi per giro. `v = k * 2*pi*R * f / n` con R = 70 mm, n = 2.
Con l'**ipotesi** k = 3,0 (rapporto vento / velocità periferica al centro coppa) si ottiene 0,660 m/s per Hz, contro `mps_per_hz: 0.667` di parametri.yaml (-1,1%).
Per 3 coppe k sta tipicamente fra 2,5 e 3,5, cioè 0,55-0,77 m/s per Hz: il valore vero si conosce solo tarando il rotore stampato (confronto con un anemometro di riferimento). A 40 m/s: circa 60 Hz.
Non è verificato che il reed dia un solo impulso per passaggio: controllarlo col multimetro/logger ruotando a mano; se ne dà due, ruotare o allontanare i magneti (spessore sotto il magnete).

## Da misurare o provare prima di stampare tutto
- Prova di stampa: sede 608 (22,15 mm), inserti, fori pilota. Regolare `cad/quote_cad.yaml`.
- Misurare modulo AS5600 (dimensioni, posizione del chip), modulo BME280, sonda, diametro palo, reed.
- Tutte le voci con terzo campo `true` in `cad/quote_cad.yaml` e i parametri `da_confermare` di `config/parametri.yaml`.
