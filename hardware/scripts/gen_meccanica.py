"""Scrive meccanica.yaml leggendo le posizioni dalla scheda finita (Python di KiCad)."""
import pcbnew
from kicad_env import HW, PROJ

b = pcbnew.LoadBoard(str(HW / f"{PROJ}.kicad_pcb"))
o = b.GetDesignSettings().GetAuxOrigin()
T = pcbnew.ToMM
X = lambda v: round(T(v - o.x), 3) + 0.0
Y = lambda v: round(T(o.y - v), 3) + 0.0          # y verso l'alto
fp = {f.GetReference(): f for f in b.GetFootprints()}
e = b.GetBoardEdgesBoundingBox()
lw = pcbnew.FromMM(0.1)                           # spessore della linea di contorno
W, H = round(T(e.GetWidth() - lw), 3), round(T(e.GetHeight() - lw), 3)
TH = T(b.GetDesignSettings().GetBoardThickness())


def box(ref):
    """Ingombro del corpo (strato F.Fab, senza testi)."""
    r = None
    for g in fp[ref].GraphicalItems():
        if g.GetLayer() == pcbnew.F_Fab and isinstance(g, pcbnew.PCB_SHAPE):
            q = g.GetBoundingBox()
            if r is None:
                r = pcbnew.BOX2I(q.GetPosition(), q.GetSize())
            else:
                r.Merge(q)
    return [X(r.GetLeft()), Y(r.GetBottom()), X(r.GetRight()), Y(r.GetTop())]


L = []
w = L.append
fmt = lambda v: "[" + ", ".join(f"{x:g}" for x in v) + "]"
w("# Generato da hardware/scripts/gen_meccanica.py dalla scheda KiCad: non modificare a mano.")
w("# Unita': mm. Origine: angolo in basso a sinistra della scheda vista dal lato componenti, sulla FACCIA SUPERIORE.")
w("# Assi: +X destra, +Y verso i morsetti (le prese RJ stanno sul bordo y = 0), +Z verso l'alto (componenti).")
w("# STEP: stessi X e Y; in Z lo zero e' la faccia INFERIORE (laminato da 0 a 1,51 mm, senza rame e solder): z_step = z + 1,6 circa.")
w("# Lo STEP NON contiene prese RJ, F1, DevKit, RFM95W e SMA (nessun modello 3D): usare gli ingombri qui sotto.")
w("# ingombro: [x_min, y_min, x_max, y_max]. z: [min, max]. da_confermare: true = misurare sul pezzo reale.")
w(f"scheda: {{larghezza_x: {W:g}, altezza_y: {H:g}, spessore: {TH:g}, z: [{-TH:g}, 0], angoli: vivi}}")
w("lato_saldature: {sporgenza_reofori: 2.5, distanza_libera_consigliata: 5, da_confermare: true}   # distanziali >= 5 mm")
w("fori_fissaggio:   # M3, non metallizzati; raggio 3,5 libero da componenti")
for r in ("H1", "H2", "H3", "H4"):
    p = fp[r].GetPosition()
    d = T(next(iter(fp[r].Pads())).GetDrillSize().x)
    w(f"  - {{nome: {r}, x: {X(p.x):g}, y: {Y(p.y):g}, diametro: {d:g}, testa_max: 7.0}}")
w("prese_rj:   # apertura verso -Y, faccia a filo del bordo y = 0; altezza dal disegno Wayconn MJEA-660X1 (14,5)")
for r, n in (("J11", "BME280"), ("J12", "INA3221"), ("J13", "AS5600"), ("J14", "sonda terreno"), ("J15", "pluviometro"), ("J16", "anemometro")):
    q = box(r)
    w(f"  - {{nome: {r}, funzione: {n}, asse_x: {(q[0]+q[2])/2:.3f}, ingombro: {fmt(q)}, z: [0, 14.5], da_confermare: true}}")
u = fp["U1"]
pads = {p.GetNumber(): p.GetPosition() for p in u.Pads()}
x1, yj1, yj3 = X(pads["J1-1"].x), Y(pads["J1-1"].y), Y(pads["J3-1"].y)
right, left = round(x1 + 15 * 2.54 + 12.125, 3), round(x1 + 15 * 2.54 + 12.125 - 51.80, 3)
yb, yt = round(yj1 - 1.27, 3), round(yj3 + 1.27, 3)
cy = round((yb + yt) / 2, 3)
w("devkit:   # ESP32-C6-DevKitC-1 su strip femmina; quote XY dal disegno Espressif v1.2")
w(f"  pcb: {{ingombro: {fmt([left, yb, right, yt])}, z: [11.0, 12.6], da_confermare: true}}   # z: strip 8,5 + distanziale dei pin 2,5")
w(f"  antenna: {{ingombro: {fmt([left - 6.35, cy - 9, left, cy + 9])}, z: [11.0, 15.8], da_confermare: true}}   # sporge oltre la scheda; lunghezza totale 58,15")
w("  usb:   # USB-C verso +X, circa 0,4 mm oltre il bordo destro (misurato sul disegno)")
for n, d in (("UART", 5.46), ("USB nativa", 19.88)):
    w(f"    - {{nome: {n}, asse_y: {yb + d:.2f}, asse_z: 14.2, larghezza_y: 9.0, altezza_z: 3.3, faccia_x: {right + 0.4:g}, da_confermare: true}}")
a28 = fp["J28"].GetPosition(); a27 = fp["J27"].GetPosition()
w("radio_lora:   # RFM95W saldato sulla scheda; nessuna zona senza rame; antenna esterna con cavetto")
w(f"  modulo: {{nome: U6, ingombro: {fmt(box('U6'))}, z: [0, 1.8]}}   # disegno HopeRF fig. 57")
w(f"  presa_ufl: {{nome: J27, x: {X(a27.x):g}, y: {Y(a27.y):g}, z: [0, 1.3], z_con_cavo: 5, da_confermare: true}}   # default, con R48")
w(f"  presa_sma: {{nome: J28, x: {X(a28.x):g}, asse_y: {Y(a28.y):g}, asse_z: 6.35, verso: -X, sporgenza_oltre_bordo_x: {11.28 - X(a28.x):.2f}, diametro_filetto: 6.35, z: [0, 9.5], montata: false, da_confermare: true}}   # con R49; Amphenol 901-143")
w("morsetti:   # a vite, passo 5,08; sul bordo alto; quote Phoenix MKDS 1,5/n-5,08 (13,8 mm dal modello 3D)")
for r, n, k in (("J20", "INA3221: POW, CH1, CH2, CH3", 4), ("J19", "pannello: +, -", 2)):
    xs = [X(next(p for p in fp[r].Pads() if p.GetNumber() == str(i + 1)).GetPosition().x) for i in range(k)]
    w(f"  - {{nome: {r}, funzione: '{n}', ingombro: {fmt(box(r))}, z: [0, 13.8], lato_ingresso_cavi: +Y, asse_viti: Z, x_viti: {fmt(xs)}, da_confermare: true}}")
w("  # spazio libero consigliato oltre il bordo alto: 20-25 mm per piegare i cavi; cacciavite da +Z")
w("connettore_batteria:   # sul bordo alto, a sinistra")
w(f"  {{nome: J10, tipo: JST XH 2 poli verticale, ingombro: {fmt(box('J10'))}, z: [0, 7], z_con_cavo: 20, da_confermare: true}}")
w("connettore_ntc:   # il cavo deve arrivare alla cella")
w(f"  {{nome: J26, tipo: JST PH 2 poli verticale, ingombro: {fmt(box('J26'))}, z: [0, 6], z_con_cavo: 15, da_confermare: true}}")
w("comandi:   # da raggiungere a scheda montata")
for r, t, h in (("SW1", "pulsante reset configurazione (premere 3 s)", 5.0), ("JP1", "alimentazione PCB/USB", 11.5), ("JP2", "GND pluviometro", 11.5),
                ("JP3", "GND anemometro", 11.5), ("JP4", "pull-up anemometro", 11.5), ("JP5", "senza INA3221 CH1", 11.5), ("JP6", "senza INA3221 CH2", 11.5), ("JP7", "senza INA3221 CH3", 11.5),
                ("JP8", "senza protezione cella", 11.5), ("JP9", "senza blocco gelo", 11.5), ("J18", "espansione", 11.5)):
    w(f"  - {{nome: {r}, funzione: {t}, ingombro: {fmt(box(r))}, z: [0, {h:g}], da_confermare: true}}")
w("spie:   # LED 3 mm, si vedono da +Z")
for r, t in (("D12", "rosso, in carica"), ("D13", "verde, carica finita")):
    q = box(r)
    w(f"  - {{nome: {r}, funzione: '{t}', x: {(q[0]+q[2])/2:.2f}, y: {(q[1]+q[3])/2:.2f}, z: [0, 7], da_confermare: true}}")
w("punti_di_misura:   # foro 1,0 mm, dal lato componenti")
for r in ("TP1", "TP2", "TP3", "TP4", "TP5", "TP6", "TP7", "TP8"):
    p = fp[r].GetPosition()
    w(f"  - {{nome: {r}, rete: {fp[r].GetValue()}, x: {X(p.x):g}, y: {Y(p.y):g}}}")
w("componenti_alti:   # oltre 7 mm")
alti = (("C4", "elettrolitico 220 uF", 13.0), ("C18", "elettrolitico 100 uF", 13.0), ("C22", "elettrolitico 47 uF", 12.0), ("C1", "elettrolitico 10 uF", 12.0),
        ("C7", "elettrolitico 10 uF", 12.0), ("C17", "elettrolitico 10 uF", 12.0), ("F1", "PTC", 15.0), ("L1", "induttanza 12 x 12", 8.0))
for r, t, h in alti:
    w(f"  - {{nome: {r}, tipo: {t}, ingombro: {fmt(box(r))}, z: [0, {h:g}], da_confermare: true}}")
w("calore:   # non coprire: circa 0,5 W in D6 a piena carica")
w(f"  - {{nome: D6, ingombro: {fmt(box('D6'))}}}")
w("altezza_massima_componenti: {z: 15.8, da_confermare: true}   # DevKit su strip; prese RJ 14,5, F1 15, morsetti 13,8")
(HW / "meccanica.yaml").write_text("\n".join(L) + "\n", encoding="utf8", newline="\n")
print("meccanica.yaml scritto,", len(L), "righe")
