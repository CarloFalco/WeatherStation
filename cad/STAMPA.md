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
| `distanziale_anelli` | 2 | ASA | in piedi | no; brim | 100% | fra gli anelli interni dei cuscinetti, si monta con loro |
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
| Inserto a caldo M3 (corto, lunghezza massima 5 mm) | 6 | corpo sensore |
| Vite M3x8 A2 (ISO 4762) | 6 coperchi + 2 banderuola + 3 coppe = 11 | |
| Vite autofilettante M2.5x8 | 2 | telaio del modulo AS5600, dal basso |
| Vite autofilettante M2.5x5 | 2 | fermareed |
| Vite M5x70 A2 | 12 | attacchi a palo dei sensori (quelli della base sono nella sezione Base) |
| Dado autobloccante M5 (DIN 985) + rondella M5 | 12 + 24 | rondella sotto testa e sotto dado; riserrare dopo qualche settimana |
| Vite M4x20 A2 + dado M4 | 2 + 2 | collari dei bracci |
| Inserto a caldo M4 | 3 | tetto schermo |
| Barra filettata M4 A2 da 86 mm, dado M4, rondella | 3 + 3 + 3 | tiranti schermo |
| Pressacavo PG7 (cavo 3-6,5 mm) | 1 | sonda |
| Silicone neutro (non acetico), frenafiletti, cianoacrilato | - | |

## Montaggio

Corpo sensore (direzione e velocità):
1. Piantare i 3 inserti M3 nelle borchie dal basso. Incollare `collare_labirinto` nella sede sul piano.
2. Solo velocità: appoggiare il reed nella sede (corpo capovolto), piegare i reofori a non meno di 3 mm dal corpo del reed tenendoli con una pinza, far uscire i fili dalle asole del `fermareed`, una goccia di silicone, avvitare il fermareed. Il reed non va stretto né forzato.
3. Infilare il cuscinetto alto nella sede dall'alto. Da sotto, appoggiare il `distanziale_anelli` nel tubo e poi piantare il cuscinetto basso: il tubetto resta chiuso fra i due (premere solo sugli anelli esterni).
   **Direzione: adesso, senza albero, eseguire il centraggio dell'AS5600** (sezione più sotto). La dima attraversa il tubetto.
4. Barra nel mozzo, dado M8 nella sede esagonale (sotto), poi un `distanziale_dado`. Infilare la barra dall'alto nel cuscinetto alto, nel tubetto (muoverlo finché si allinea) e nel cuscinetto basso. Da sotto: l'altro `distanziale_dado` e il dado M8 inferiore. Frenafiletti, stringere senza precaricare: deve girare libero.
5. Sopra il mozzo: rondella EPDM e dado cieco.
6. Direzione: incollare il magnete nel `portamagnete` e il portamagnete in fondo alla barra, a battuta sul dado.
7. Posare il cavo nell'intaglio, chiudere il coperchio con 3 M3x8, sigillare l'intaglio col silicone. Il foro di scolo resta aperto e in basso.
8. Controllare il magnete con i registri dell'AS5600 (vedi sotto).

## Centraggio AS5600 (prima dell'albero)

Il datasheet ammette al massimo 0,25 mm fra asse di rotazione e centro del chip. La dima porta il chip sull'asse dei cuscinetti veri, quindi annulla la posizione ignota del chip sul modulo e gli errori di stampa di corpo e coperchio.

1. Prova a banco: la dima deve scorrere nel foro di un 608 senza gioco sensibile (carteggiare se forza). La barra M8 dove poggiano i due cuscinetti deve misurare almeno 7,95 mm: una M8 filettata di solito è più sottile, quindi avvolgere un giro di nastro sottile (kapton o alluminio) in quei due punti finché il cuscinetto entra con leggera resistenza. Il nastro va messo prima di montare l'albero.
2. Cuscinetti, `distanziale_anelli` fra loro e collare già montati nel corpo, **senza albero**.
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

## Da misurare prima di stampare

Elenco unico in fondo al file.

# Base stazione

Stato: **progettato / verificato-software** (`check.py`, sezione `[base]`). Niente stampato, niente provato all'acqua.

## Pezzi

| Pezzo | Qtà | Materiale | Appoggio sul piatto | Supporti | Riempimento | Note |
|-------|-----|-----------|---------------------|----------|-------------|------|
| `provino_stampa` | 1 | ASA | di piatto | no | 100% | **da stampare per primo** (vedi sotto) |
| `base_corpo` | 1 | ASA | schiena in basso | **sì**: apertura passacavi (ponte di 101 mm), bordo del gocciolatoio, collare dello scolo | 30%, 5 perimetri | 208 x 214 mm: su un piatto 220 x 220 restano 3 mm per lato sul lato lungo, quindi brim di 2,5 mm al massimo |
| `base_coperchio` | 1 | ASA | faccia esterna in basso | no | 100% sul bordo, 5 perimetri | |
| `passacavi_posteriore`, `passacavi_anteriore` | 1+1 | ASA | di piatto | no | 100% | |
| `fascetta_caricatore`, `fascetta_ina3221` | 1+1 | PETG | di piatto | no | 100% | |
| `staffa_base` | 2 | ASA | in piedi (asse palo verticale) | no | 50%, 5 perimetri | |
| `mensola_tetto` | 1 | ASA | in piedi, base piatta in basso | no | 50%, 5 perimetri | |
| `tetto` | 1 | ASA bianco | di piatto, guide in alto | no | 40%, 5 perimetri | 200 x 190 mm |
| `fermo_pannello` | 1 | ASA | di piatto | no | 100% | |
| `cavallotto_palo` | 3 dei 6 | ASA | in piedi | no | 60% | |

## Ritiro e deformazioni dell'ASA
1. Stampare `provino_stampa` con le stesse impostazioni dei pezzi grandi. Misurare la lunghezza (nominale 150 mm): fattore XY = 150 / misurata. Provare anche sede 608, inserti, fori pilota e la gola con il cordino.
2. Applicare il fattore nello slicer (tipico 1,004-1,007). `base_corpo` misura 208 x 214 mm: con fattore 1,01 diventa 210 x 216 e il brim non può superare 2 mm. Oltre 1,02 non entra più in un piatto da 220.
3. Pezzi da circa 210 mm (corpo, coperchio): camera chiusa a porte sempre chiuse, nessuna ventola di raffreddamento sul pezzo, primo strato lento e ben pulito il piano. Dischi antisollevamento (diametro fino a 8 mm) nello slicer ai quattro angoli: gli spigoli arrotondati lasciano lo spazio. A fine stampa lasciar raffreddare in camera chiusa fino a temperatura ambiente prima di staccare.

## Viteria e componenti

| Componente | Qtà | Uso |
|------------|-----|-----|
| Inserto a caldo M3, lunghezza massima 5 mm | 22 | 4 scheda, 4 staffe a palo, 6 orecchie, 4 passacavi, 4 mensola (fori da 6-7 mm) |
| Vite M3x6 A2 | 4 + 2 | scheda; fermo pannello (autofilettanti) |
| Vite M3x8 A2 | 4 + 4 + 4 | staffe sulla schiena, passacavi, tetto su mensola |
| Vite M3x10 A2 | 6 | coperchio |
| Autofilettante M2.5x6 / M2.5x8 | 2 / 4 | portabatteria / fascette |
| Vite M5x60 A2 (ISO 4762) | 8 | 2 staffe della base: il dado sta nella sede, non usare viti più lunghe |
| Vite M5x70 A2 | 4 | mensola del tetto |
| Dado autobloccante M5 (DIN 985) | 12 | |
| Rondella M5 (DIN 125) | 16 | 12 sotto testa, 4 sotto i dadi della mensola |
| Cordino in silicone **espanso** (spugna) d 3 mm | circa 80 cm | guarnizione: non usare gomma piena, il coperchio non riesce a schiacciarla |
| Portafusibile in linea 5x20 con fusibile 3 A, 2 fascette da 3,6 mm | 1 | sul filo + della batteria (D-038) |
| Portabatteria 18650 singolo, cella protetta | 1 + 1 | |
| Modulo caricatore CN3791, modulo INA3221 | 1 + 1 | |
| Pigtail SMA a paratia (filetto utile almeno 6 mm) + stilo 868 MHz | 1 + 1 | sul fondo |
| Membrana adesiva ePTFE (sfiato), rete antinsetto adesiva d 10 (scolo), silicone neutro | 1 | |

## Montaggio

1. Inserti a caldo nel corpo (4 colonnine scheda, 4 sulla schiena da fuori, 6 orecchie, 4 nel fondo) e nella mensola.
2. **Prima** infilare i 4 dadi M5 autobloccanti nelle sedi esagonali di ogni `staffa_base` (faccia verso il contenitore), poi avvitare le staffe alla schiena (M3x8, fori ciechi). Dopo non si possono più inserire.
3. **Rifilare i reofori sul lato saldature a 2,5 mm**, in particolare quelli di Q1: nel modello 3D sporgono 8 mm e toccherebbero la schiena.
4. Scheda sulle colonnine (M3x6). Portabatteria, moduli nelle sponde, fascette. Portafusibile sui due appoggi sopra la cella, una fascetta per appoggio.
5. SMA sul fondo col dado nella sede all'interno; membrana sul camino dello sfiato; rete incollata nel collare dello scolo (da fuori).
6. Cavi: passare le spine RJ già crimpate dei 5 sensori dall'apertura del fondo (piastra tolta), innestarle, innestare il cavo interno di J12, poi il cavo del pannello e i fili dei moduli nei morsetti. Chiudere le due metà del passacavi attorno ai cavi (M3x8 da sotto), silicone nei fori. Fare un'ansa di gocciolamento sotto il contenitore.
7. Cordino nella gola con la giunzione in basso, coperchio, 6 M3x10 dal fronte a mano, in croce.
8. Su palo: staffe della base con i cavallotti (M5x60, rondella sotto testa). Mensola col suo cavallotto (M5x70, rondelle, dado autobloccante) e tetto sopra, orientati a sud: fra tetto e coperchio almeno 15 mm. Il contenitore può avere un orientamento diverso dal tetto.
9. Pannello dall'alto nelle guide, cavo nell'asola, `fermo_pannello` avvitato da **sotto** il tetto.
10. Dopo qualche settimana riserrare tutti i bulloni del palo: l'ASA si assesta.

**Cavo RJ piatto**: se i sensori usano cavo telefonico piatto, impostare `base.cavo_forma` a `piatto` in `quote_cad.yaml` (misure in `base.cavo_piatto`), rigenerare con `check.py` e stampare il passacavi nuovo.

## Cablaggio interno

Tutti i fili di potenza arrivano ai morsetti a vite sul **bordo alto** della scheda; i collegamenti fra un pezzo e l'altro li fanno le piste. Da fuori entrano solo il cavo del pannello e quelli dei sensori. Schema completo, errori da evitare e sezione dei fili: `docs/cablaggio-alimentazione.md`.

| Morsetto (da sinistra) | Rif. | Filo | Da dove viene |
|------------------------|------|------|---------------|
| 1 PANNELLO SOLARE, + / - | J19 | pannello + e - | dal fondo (foro a sinistra delle prese), su per la corsia sinistra |
| 2 INA3221 CH3, IN+ / IN- | J20 | IN+3 e IN-3 | modulo INA3221 (in alto a sinistra) |
| 3 CARICATORE INGRESSO, + / - | J21 | ingresso del caricatore | CN3791 (in basso a sinistra) |
| 4 CARICATORE USCITA BAT, + / - | J22 | BAT+ e BAT- | CN3791 |
| 5 INA3221 CH2, IN+ / IN- | J23 | IN+2 e IN-2 | modulo INA3221 |
| 6 BATTERIA, + / - | J24 | batteria (oppure J10, mai insieme) | + dalla cima della cella al portafusibile 3 A, poi a J24; - insieme al + |
| 7 INA3221 CH1, IN+ / IN- | J25 | IN+1 e IN-1 | modulo INA3221 |

- J12 "INA3221" (presa RJ): cavo interno di dati e alimentazione, da J12 (sotto la scheda) al modulo INA3221 passando davanti alla corsia sinistra. Non esce dal contenitore: cavo RJ corto, spina da un lato e fili sul modulo dall'altro.
- J10 (JST XH, fianco sinistro della scheda): alternativa a J24 per un portabatteria con spina.
- Negativi dei morsetti "-": **mai** al GND della scheda (D-016).
- Ogni fascio sale fra i moduli e la scheda, corre nei 22 mm sopra il bordo alto ed entra nel morsetto da sopra (+Y). Le viti si serrano dal fronte (0,5-0,6 Nm).
- Senza INA3221: morsetti 2, 5, 7 vuoti e cappucci su JP7, JP6, JP5. Con il modulo montato i tre restano aperti.
- Cella con il polo **+ in alto**: il filo + passa subito dal fusibile da 3 A, sostituibile dal fronte a coperchio tolto.
- Fusibile e batteria per ultimi, dopo il controllo della polarità col tester.
- Antenna: modulo LoRa -> pigtail lungo il fianco sinistro -> SMA sul fondo, lontano dalla batteria.

Per programmare: coperchio tolto, spina USB-C diritta (fino a 25 mm) da destra. SW1, JP1-JP7, J18 e J5 dal fronte. La cella si sfila dal fronte senza smontare la scheda.

## Limiti dichiarati
- Antenna a circa 68 mm dalla **superficie** di un palo metallico: la portata va provata; se serve, spostarla con un cavo più lungo.
- Il tetto col pannello è a sbalzo: resistenza al vento non calcolata.
- Cordino: freccia del coperchio stimata 0,42 mm su 0,8 di schiacciamento, con un carico del cordino ipotizzato (0,12 N/mm). Se sui bordi alto e basso la carta del collaudo si bagna, usare un cordino più morbido.
- Ombra sul frontale col sole di fronte: 30 gradi 48%, 45 gradi 67%, 60 gradi 100%.
- Posizione di moduli, portabatteria, fori dei morsetti, scatola del pannello e prese RJ: stimate (`quote_cad.yaml`, `meccanica.yaml`).

# Quote da confermare

## Bloccano la stampa: misurare prima, nell'ordine

| # | Cosa misurare | Valore usato oggi | Pezzi coinvolti |
|---|---------------|-------------------|-----------------|
| 1 | Diametro del palo | 40 mm | braccio, cavallotto_palo (6), staffa_schermo, staffa_base, mensola_tetto |
| 2 | Stampante e tolleranze: `provino_stampa` (ritiro, sede 608 22,15, inserti, fori pilota, gola) e costole del coperchio sensore | sede +0,15; gioco 0,20; inserto M3 4,0, lungo max 5 | tutti |
| 3 | Cordino in silicone espanso: diametro reale e durezza | d 3, gola 3,2 x 2,2 | base_corpo, base_coperchio |
| 4 | Pannello solare: dimensioni, spessore, posizione della scatola del cavo | 170 x 170 x 3; asola 40 x 30 | tetto, fermo_pannello |
| 5 | Modulo caricatore e modulo INA3221: ingombro | 45 x 25 x 15 e 40 x 25 x 15 | base_corpo, fascette |
| 6 | Portabatteria e cella | 22 x 78 x 21; fori a 40; cella 18,6 x 70 | base_corpo |
| 7 | Portafusibile 3 A in linea | 14 x 55 x 13 | base_corpo |
| 8 | Cavi: forma e diametro dei sensori, diametro del pannello | tondo 6 (piatto 6 x 2,5); pannello 4 | passacavi, corpo sensore |
| 9 | Prese e spine RJ: asse della spina e ingombro | asse 7; spina 12 x 8, fuori di 14 | passacavi, apertura sul fondo |
| 10 | Presa SMA a paratia: foro, dado e **lunghezza del filetto** | foro 6,5; sede 13; filetto 9 (ne servono 6) | base_corpo |
| 11 | Modulo AS5600: dimensioni, posizione del chip, spessore del PCB | 23 x 23 x 4; chip al centro | coperchio_as5600, telaio_modulo |
| 12 | Barra M8, dima e magnete AS5600 | barra >= 7,95 con nastro; magnete 6 x 2,5 | dima_centraggio, portamagnete |
| 13 | Reed e magneti dell'anemometro | reed 2,7 x 14 (senza datasheet); magneti 4 x 10 | corpo_sensore, fermareed, mozzo_rotore |
| 14 | Modulo BME280 | 15 x 12 x 4 | schermo_base |
| 15 | Sonda del terreno | 98 x 23 x 6; 32 di elettronica | sonda_cappuccio, mezzi tappi |
| 16 | Pressacavo PG7 | foro 11,8; esagono 19 | sonda_cappuccio |

Anche le altezze in `hardware/meccanica.yaml` (prese, DevKit, modulo LoRa, morsetti) sono stimate: nel coperchio restano almeno 3 mm. Il reed GPS14A non ha datasheet.

## Secondarie

Non fermano la stampa: margini, ingombri con spazio attorno, ipotesi di calcolo. Valori e fonti in `quote_cad.yaml` e `config/parametri.yaml`.

- `cuscinetto`: anello_int_d, anello_est_s, gioco_radiale
- `viteria`: m25_testa_h, m8_cieco_esagono_h, inserto_m3_l, inserto_m4_l, rondella_epdm_d, rondella_epdm_h
- `magnete_as5600`: sede_gioco
- `chip_as5600`: piedini_h
- `magnete_reed`: sede_gioco_r, sede_gioco_l
- `corpo`: centraggio_residuo, dado_gioco, foro_barra_gioco, distanziale_gioco, sede_braccio_gioco_h, portamagnete_gioco, spalla_d, standoff, distanziale_d
- `mozzo`: tenone_gioco
- `anemometro`: fattore_k, fattore_k_min, fattore_k_max
- `braccio`: dado_collare_gioco
- `schermo`: guida_libera, traversa_sotto, comp_margine_l, comp_margine_p
- `sonda`: jst_l, jst_p, jst_h, comp_margine, comp_sopra_tappo, pg7_h, pg7_esagono_gioco, cavo_d
- `telaio`: sovrapposizione
- `densita`: asa
- `base`: modulo_asa, scolo_rete_d, margine_sotto, morsetti_ingresso_w, cacciavite_d, cavo_potenza_d, cavo_antenna_d, modulo_rialzo, antenna_d, antenna_l, sfiato_foro, margine_z, margine_spina_w, usb_dentro, usb_spina_l, usb_spina_h, usb_spina_w
- `tetto`: gioco
- `parametri`: gateway, lora, pluviometro, anemometro

Da tarare sul campo: `anemometro.fattore_k` e `mps_per_hz`, `pluviometro.mm_per_impulso`.
