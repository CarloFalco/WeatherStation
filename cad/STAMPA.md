# Stampa e montaggio

Stato: **progettato / verificato-software** (`python cad/check.py`). Nessun pezzo è stato stampato o provato.
Parti sensori e base stazione (sezione "Base stazione" in fondo). Pluviometro: `produci: false`.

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
| `telaio_modulo` | 1 | ASA | di piatto | no | 100% | stringe il modulo AS5600 |
| `dima_centraggio` | 1 | ASA | pomello in basso | no; brim | 100% | attrezzo, non resta montato; strato 0,12 |
| `distanziale_anelli` | 2 | ASA | in piedi | no | 100% | fra gli anelli interni dei cuscinetti |
| `distanziale_dado` | 4 | ASA | di piatto | no | 100% | fra dado e anello interno |
| `mozzo_banderuola` | 1 | ASA | capovolto | no | **100%** | entra nel bilanciamento |
| `banderuola_coda` | 1 | ASA | in piedi, pinna verticale | no; brim | **100%** | entra nel bilanciamento |
| `banderuola_naso` | 1 | ASA | di piatto | no | **100%** | entra nel bilanciamento |
| `mozzo_rotore` | 1 | ASA | capovolto | no | **100%** | |
| `braccio_coppa` | 3 | ASA | bordo coppa e braccio in basso | di norma no; interni solo se la cima della coppa cede | **100%** | stampare i 3 insieme, stesso filamento |
| `fermareed` | 1 | ASA | di piatto | no | 100% | |
| `braccio` | 2 | ASA | faccia inferiore (canale cavo sul piatto) | no | 40%, 5 perimetri | 212 x 72 mm |
| `cavallotto_palo` | 6 | ASA | in piedi | no | 60% | 2 bracci, 1 schermo, 2 base, 1 tetto |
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
| Barra filettata M8 A2 | 2 spezzoni: 80 mm (direzione), 76 mm (velocità) | inox A2: non arrugginisce e disturba poco il magnete |
| Dado M8 A2 (ISO 4032) | 4 + 1 contrappeso | |
| Dado cieco M8 A2 (DIN 1587) + rondella EPDM 8x17x1 | 2 + 2 | tenuta sopra il mozzo |
| Vite M8x25 A2 (ISO 4017) | 1 | contrappeso banderuola |
| Magnete **diametrale** 6x2,5 mm | 1 | AS5600 |
| Magnete cilindrico N35 4x10 mm (assiale) | 2 | anemometro, incollati coricati |
| Reed GPS14A 2,7x14 mm | 1 | |
| Modulo AS5600, modulo BME280, sonda capacitiva v1.2 | 1+1+1 | |
| Inserto a caldo M3 (corto, <= 5,7 mm) | 6 | corpo sensore |
| Vite M3x8 A2 (ISO 4762) | 6 coperchi + 2 banderuola + 3 coppe = 11 | |
| Vite autofilettante M2.5x8 | 2 | telaio del modulo AS5600, dal basso |
| Vite autofilettante M2.5x5 | 2 | fermareed |
| Vite M5x70 A2 + dado M5 | 24 + 24 | 6 attacchi a palo (sensori e base) |
| Vite M4x20 A2 + dado M4 | 2 + 2 | collari dei bracci |
| Inserto a caldo M4 | 3 | tetto schermo |
| Barra filettata M4 A2 da 86 mm, dado M4, rondella | 3 + 3 + 3 | tiranti schermo |
| Pressacavo PG7 (cavo 3-6,5 mm) | 1 | sonda |
| Silicone neutro (non acetico), frenafiletti, cianoacrilato | - | |

## Montaggio

Corpo sensore (direzione e velocità):
1. Piantare i 3 inserti M3 nelle borchie dal basso. Incollare `collare_labirinto` nella sede sul piano.
2. Solo velocità: appoggiare il reed nella sede (corpo capovolto), piegare i reofori a non meno di 3 mm dal corpo del reed tenendoli con una pinza, far uscire i fili dalle asole del `fermareed`, una goccia di silicone, avvitare il fermareed. Il reed non va stretto né forzato.
Direzione: fra il punto 3 e il punto 4 va fatto il centraggio dell'AS5600 (sezione più sotto).

3. Infilare il cuscinetto alto nella sede dall'alto (premere solo sull'anello esterno).
4. Barra nel mozzo, dado M8 nella sede esagonale (sotto), poi un `distanziale_dado`. Infilare la barra dall'alto nel cuscinetto alto. Da sotto: `distanziale_anelli`, cuscinetto basso (spinto nella sua sede), l'altro `distanziale_dado`, dado M8 inferiore. Frenafiletti, stringere senza precaricare: deve girare libero.
5. Sopra il mozzo: rondella EPDM e dado cieco.
6. Direzione: incollare il magnete nel `portamagnete` e il portamagnete in fondo alla barra, a battuta sul dado.
7. Posare il cavo nell'intaglio, chiudere il coperchio con 3 M3x8, sigillare l'intaglio col silicone. Il foro di scolo resta aperto e in basso.
8. Controllare il magnete con i registri dell'AS5600 (vedi sotto).

## Centraggio AS5600 (prima dell'albero)

Il datasheet ammette al massimo 0,25 mm fra asse di rotazione e centro del chip. La dima porta il chip sull'asse dei cuscinetti veri, quindi annulla la posizione ignota del chip sul modulo e gli errori di stampa di corpo e coperchio.

1. Prova a banco: la dima deve scorrere nel foro di un 608 senza gioco sensibile (carteggiare se forza). La barra M8 dove poggiano i due cuscinetti deve misurare almeno 7,95 mm: una M8 filettata di solito è più sottile, quindi avvolgere un giro di nastro sottile (kapton o alluminio) in quei due punti finché il cuscinetto entra con leggera resistenza. Il nastro va messo prima di montare l'albero.
2. Cuscinetti e collare già montati nel corpo, **senza albero**.
3. Modulo AS5600 (LED rimosso, 3,3 V, fili saldati) sugli appoggi del `coperchio_as5600`, chip verso l'alto. `telaio_modulo` sopra, le 2 viti M2.5x8 dal fondo appena puntate: il modulo deve potersi muovere.
4. Chiudere il coperchio sul corpo con le 3 M3x8, allineando l'intaglio del cavo. Le costole entrano a forzare: premere in piano.
5. Infilare la `dima_centraggio` dall'alto nei due cuscinetti; ruotandola piano scende sul corpo del SOIC8 e vi si calza (0,6 mm). Muovendosi si porta dietro il modulo. Non forzare.
6. Con la dima calzata, stringere le 2 viti del telaio a poco a poco e alternate. La dima deve restare libera di ruotare di pochi gradi; se si impunta, allentare e rifare.
7. Sfilare la dima, togliere il coperchio (le viti del telaio restano strette), montare albero e portamagnete, richiudere con l'intaglio nello stesso punto. Un punto di silicone sulle teste delle 2 viti.

Disassamento residuo calcolato nel caso peggiore: vedi `check.py`, sezione `[centraggio]`. La somma vale solo con albero >= 7,95 mm nei cuscinetti, dima a filo (0,04 mm sul diametro) e sede fedele entro 0,05 mm per lato: misurare la dima stampata. Sono tolleranze strette per FDM: la verifica finale è quella con i registri qui sotto.

### Verifica con AGC e magnitudine (I2C, indirizzo 0x36)

Registri (datasheet AS5600, p. 18-20): STATUS `0x0B` (MD bit 5 magnete rilevato, ML bit 4 debole, MH bit 3 forte), AGC `0x1A` (0-128 a 3,3 V), MAGNITUDE `0x1B`-`0x1C`, RAW ANGLE `0x0C`-`0x0D`.

1. STATUS: MD = 1, ML = 0, MH = 0.
2. AGC: deve stare verso metà scala, circa 64. Vicino a 128 magnete lontano o debole: ridurre il traferro. Vicino a 0: aumentarlo (spostare il portamagnete sulla barra prima che la colla indurisca, o usare un magnete diverso).
3. Ruotare la banderuola di un giro leggendo MAGNITUDE e AGC ogni 45 gradi. Devono restare quasi costanti; una variazione periodica a un ciclo per giro indica magnete o chip fuori asse o inclinati. Come soglia pratica (non da datasheet) rifare il centraggio se MAGNITUDE varia di oltre il 10%.
4. La magnitudine non misura i millimetri di disassamento. Per un controllo sull'angolo, fermare la banderuola ogni 90 gradi (riferimento esterno) e confrontare RAW ANGLE: annotare lo scarto.

## Banderuola e anemometro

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

# Base stazione

Stato: **progettato / verificato-software** (`check.py`, sezione `[base]`). Niente stampato, niente provato all'acqua.

## Pezzi

| Pezzo | Qtà | Materiale | Appoggio sul piatto | Supporti | Riempimento | Note |
|-------|-----|-----------|---------------------|----------|-------------|------|
| `base_corpo` | 1 | ASA | schiena in basso | **sì**: apertura passacavi (ponte di 101 mm) e sotto il bordo del gocciolatoio | 30%, 5 perimetri | 207 x 188 mm, brim e camera chiusa |
| `base_coperchio` | 1 | ASA | faccia esterna in basso | no | 100% sul bordo, 5 perimetri | |
| `passacavi_posteriore`, `passacavi_anteriore` | 1+1 | ASA | di piatto | no | 100% | |
| `fascetta_caricatore`, `fascetta_ina3221` | 1+1 | PETG | di piatto | no | 100% | |
| `staffa_base` | 2 | ASA | in piedi (asse palo verticale) | no | 50%, 5 perimetri | |
| `mensola_tetto` | 1 | ASA | in piedi, base piatta in basso | no | 50%, 5 perimetri | |
| `tetto` | 1 | ASA bianco | di piatto, guide in alto | no | 40%, 5 perimetri | 200 x 190 mm |
| `fermo_pannello` | 1 | ASA | di piatto | no | 100% | |
| `cavallotto_palo` | 3 dei 6 | ASA | in piedi | no | 60% | |

## Viteria e componenti

| Componente | Qtà | Uso |
|------------|-----|-----|
| Inserto a caldo M3 (<= 5,7 mm) | 22 | 4 scheda, 4 staffe a palo, 6 orecchie, 4 passacavi, 4 mensola |
| Vite M3x6 A2 | 4 + 2 | scheda; fermo pannello (autofilettanti) |
| Vite M3x8 A2 | 4 + 4 + 4 | staffe sulla schiena, passacavi, tetto su mensola |
| Vite M3x10 A2 | 6 | coperchio |
| Autofilettante M2.5x6 / M2.5x8 | 2 / 4 | portabatteria / fascette |
| M5x70 A2 + dado | 12 + 12 | 3 attacchi a palo della base |
| Cordino in gomma d 2 mm | circa 75 cm | guarnizione (in alternativa anello in TPU) |
| Portabatteria 18650 singolo, cella protetta | 1 + 1 | |
| Modulo caricatore CN3791, modulo INA3221 | 1 + 1 | |
| Pigtail SMA a paratia + stilo 868 MHz | 1 + 1 | sul fondo |
| Membrana adesiva ePTFE (sfiato), silicone neutro | 1 | |

## Montaggio

1. Inserti a caldo nel corpo (4 colonnine scheda, 4 sulla schiena da fuori, 6 orecchie, 4 nel fondo) e nella mensola.
2. Staffe a palo sulla schiena (M3x8, fori ciechi: la schiena non si fora).
3. **Rifilare i reofori sul lato saldature a 2,5 mm**, in particolare quelli di Q1: nel modello 3D sporgono 8 mm e toccherebbero la schiena.
4. Scheda sulle colonnine (M3x6). Portabatteria, moduli nelle sponde, fascette.
5. SMA sul fondo col dado all'interno; membrana sul camino dello sfiato.
6. Cavi: passare le spine RJ già crimpate dall'apertura del fondo (piastra tolta), innestarle, poi il cavo del pannello e i fili dei moduli nei morsetti. Chiudere le due metà del passacavi attorno ai cavi (M3x8 da sotto), silicone nei fori. Fare un'ansa di gocciolamento sotto il contenitore.
7. Cordino nella gola (giunzione in basso o di lato, non in alto), coperchio, 6 M3x10 dal fronte a mano, in croce.
8. Su palo: cavallotti (M5x70). Mensola e tetto sopra, orientati a sud: fra tetto e coperchio almeno 15 mm, senza toccarsi. Il contenitore può avere un orientamento diverso dal tetto.
9. Pannello dall'alto nelle guide, cavo nell'asola, `fermo_pannello` avvitato da **sotto** il tetto.

## Cablaggio (percorsi)

Tutti i cavi di potenza arrivano ai morsetti a vite sul bordo alto della scheda (D-036); salgono nella corsia fra moduli e scheda e si serrano con un cacciavite dal fronte. Da fuori entrano solo il cavo del pannello e i sensori.

- Pannello: dal fondo (foro a sinistra delle prese) ai morsetti.
- CN3791 (ingresso e uscita): dal modulo ai morsetti.
- INA3221 (6 fili, CH1-CH3): dal modulo ai morsetti; il cavo RJ va in J12.
- Portabatteria: corsia in basso, poi su fino ai morsetti.
- Antenna: modulo LoRa -> pigtail lungo il fianco sinistro -> SMA sul fondo, lontano dalla batteria.

I negativi di pannello, caricatore e batteria vanno ai morsetti del negativo batteria, **mai** al GND della scheda (D-016). I nomi dei morsetti si trovano in `docs/cablaggio-alimentazione.md`.

Per programmare: coperchio tolto, spina USB-C diritta (fino a 25 mm) da destra. SW1, JP1-JP4, J18 e J5 dal fronte. La cella si sfila dal fronte senza smontare la scheda.

## Limiti dichiarati
- Antenna a circa 68 mm dall'asse di un palo metallico: la portata va provata; se serve, spostarla con un cavo più lungo.
- Il tetto col pannello è a sbalzo: resistenza al vento non calcolata.
- Ombra sul frontale col sole di fronte: 57% a 30 gradi di elevazione, 76% a 45, 100% a 60.
- Posizione di moduli, portabatteria, morsetti, scatola del pannello e prese RJ: stimate (`quote_cad.yaml`, `meccanica.yaml`).

