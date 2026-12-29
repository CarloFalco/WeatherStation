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
w("# Lo STEP NON contiene prese RJ, F1, DevKit e modulo LoRa (nessun modello 3D): usare gli ingombri qui sotto.")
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
w("radio_lora:   # modulo su J17; antenna SMA e orientazione dipendono dal modulo reale")
for z in b.Zones():
    if z.GetZoneName() == "radio_lora":
        q = z.GetBoundingBox()
        w(f"  zona_senza_rame: {fmt([X(q.GetLeft()), Y(q.GetBottom()), X(q.GetRight()), Y(q.GetTop())])}")
w("  modulo: {dimensioni: [30, 25, 8], z_max: 20, da_confermare: true}")
q = [min(X(p.GetPosition().x) for p in fp["J17"].Pads()), min(Y(p.GetPosition().y) for p in fp["J17"].Pads()),
     max(X(p.GetPosition().x) for p in fp["J17"].Pads()), max(Y(p.GetPosition().y) for p in fp["J17"].Pads())]
w(f"  pin_connettore: {fmt(q)}")
w("morsetti:   # a vite, passo 5,08; sul bordo alto; quote Phoenix MKDS 1,5/2-5,08 (13,8 mm dal modello 3D)")
for r, n in (("J19", "1 pannello"), ("J20", "2 INA3221 CH3"), ("J21", "3 caricatore ingresso"), ("J22", "4 caricatore uscita batteria"),
             ("J23", "5 INA3221 CH2"), ("J24", "6 batteria"), ("J25", "7 INA3221 CH1")):
    a, c = (next(p for p in fp[r].Pads() if p.GetNumber() == k).GetPosition() for k in ("1", "2"))
    w(f"  - {{nome: {r}, funzione: {n}, ingombro: {fmt(box(r))}, z: [0, 13.8], lato_ingresso_cavi: +Y, asse_viti: Z, x_vite_1: {X(a.x):g}, x_vite_2: {X(c.x):g}, da_confermare: true}}")
w("  # spazio libero consigliato oltre il bordo alto: 20-25 mm per piegare i cavi; cacciavite da +Z")
w("connettore_batteria:")
w(f"  {{nome: J10, tipo: JST XH 2 poli verticale, ingombro: {fmt(box('J10'))}, z: [0, 7], z_con_cavo: 20, da_confermare: true}}")
w("comandi:   # da raggiungere a scheda montata")
for r, t, h in (("SW1", "pulsante reset configurazione (premere 3 s)", 5.0), ("JP1", "alimentazione PCB/USB", 11.5), ("JP2", "GND pluviometro", 11.5),
                ("JP3", "GND anemometro", 11.5), ("JP4", "pull-up anemometro", 11.5), ("JP5", "senza INA3221 CH1", 11.5), ("JP6", "senza INA3221 CH2", 11.5), ("JP7", "senza INA3221 CH3", 11.5), ("J18", "espansione", 11.5)):
    w(f"  - {{nome: {r}, funzione: {t}, ingombro: {fmt(box(r))}, z: [0, {h:g}], da_confermare: true}}")
w("componenti_alti:   # oltre 7 mm")
for r, t, h in (("Q1", "TO-220 verticale", 21.0), ("C4", "elettrolitico 220 uF", 13.0), ("C1", "elettrolitico 10 uF", 12.0),
                ("C7", "elettrolitico 10 uF", 12.0), ("C17", "elettrolitico 10 uF", 12.0), ("F1", "PTC", 15.0)):
    w(f"  - {{nome: {r}, tipo: {t}, ingombro: {fmt(box(r))}, z: [0, {h:g}], da_confermare: true}}")
w("altezza_massima_componenti: {z: 21, da_confermare: true}")
(HW / "meccanica.yaml").write_text("\n".join(L) + "\n", encoding="utf8", newline="\n")
print("meccanica.yaml scritto,", len(L), "righe")
