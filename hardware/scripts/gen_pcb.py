"""Costruisce weatherstation.kicad_pcb. Si esegue con il Python di KiCad (modulo pcbnew); lo lancia build_pcb.py.

  gen_pcb.py piazza <netlist.xml> <out.dsn>   footprint, contorno, zone, serigrafia, file Specctra per Freerouting
  gen_pcb.py sbroglia <in.ses>                importa le piste, riempie i piani di massa, salva

Coordinate: mm dall'angolo in alto a sinistra della scheda, y verso il basso, riferite al pad 1; rotazione antioraria,
vista lato componenti. L'origine ausiliaria (export, meccanica.yaml) e' l'angolo in basso a sinistra, y verso l'alto.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import pcbnew
from kicad_env import HW, PROJ, SHARE

DY = 21.0                                           # fascia di alimentazione sul bordo alto; il resto della scheda sta DY piu' in basso
W, H = 100.0, 100.0 + DY
OX, OY = 100.0, 50.0                                # posizione della scheda sul foglio
PCB = HW / f"{PROJ}.kicad_pcb"
mm, tomm = pcbnew.FromMM, pcbnew.ToMM
V = lambda x, y: pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))
F, B = pcbnew.F_Cu, pcbnew.B_Cu

RJC = [11.25 + 15.5 * i for i in range(6)]          # assi delle prese RJ
RJY = 110.16                                        # pad 1: faccia della presa a filo del bordo inferiore
RA, RB, RC = 95.6, 80.4, 66.2                       # file di componenti verticali

PLACE = {
    # DevKit coricata: USB a filo del bordo destro, antenna verso il centro
    "U1": (49.775, 54.13, 90), "H1": (4, 4, 0), "H2": (96, 4, 0), "H3": (4, 101.5, 0), "H4": (96, 101.5, 0),
    # connettori di potenza sul bordo alto: batteria, NTC, INA3221, pannello
    "J10": (14.5, 5.0, 180), "J26": (22.0, 4.5, 0), "J20": (46.5, 4.9, 180), "J19": (89.4, 4.9, 180),
    # ingresso pannello
    "Q5": (93.6, 15.6, 0), "Q10": (85.2, 17.5, 180), "R26": (89.6, 17.55, 270), "D8": (93.4, 20.9, 0), "C18": (79.8, 18.2, 180), "TP8": (84.15, 21.0, 0),
    # buck: anello C19, Q4, D6, D7
    "C19": (78.3, 12.0, 180), "Q4": (77.3, 8.0, 180), "D6": (69.5, 8.0, 0), "D7": (69.5, 12.0, 0), "L1": (57.5, 8.9, 180),
    "R33": (66.95, 15.1, 0), "C26": (71.45, 15.1, 0), "R1": (47.9, 13.6, 180), "C23": (45.9, 18.1, 270), "C22": (40.0, 19.3, 0),
    # controllore CN3791
    "U3": (66.0, 24.5, 270), "C20": (70.5, 24.5, 90), "C27": (72.9, 24.3, 90), "R24": (61.0, 21.4, 180), "C21": (57.0, 21.4, 180), "R23": (60.5, 27.7, 180),
    "R22": (84.66, 27.85, 180), "R25": (98.0, 18.0, 270), "D12": (87.0, 25.0, 0), "D13": (92.0, 25.0, 0),
    # ponticelli senza INA3221, nodo POW
    "JP6": (31.5, 14.0, 90), "JP5": (31.5, 17.7, 90), "JP7": (39.6, 14.0, 90), "TP5": (26.5, 11.2, 0), "R50": (39.2, 27.6, 0),
    # protezione della cella e batteria invertita
    "TP6": (6.2, 9.6, 0), "JP8": (6.0, 13.0, 0), "Q7": (10.95, 13.0, 270), "Q8": (10.95, 19.0, 90), "Q1": (11.9, 25.0, 90), "TP7": (7.9, 22.9, 0),
    "U4": (17.5, 15.5, 0), "C24": (21.6, 15.5, 90), "D14": (25.5, 15.5, 180), "R36": (22.0, 19.8, 180), "R31": (26.5, 19.8, 180), "D10": (21.4, 23.4, 0),
    "R32": (14.9, 20.5, 180), "R34": (16.5, 22.9, 0), "Q9": (17.0, 27.2, 180), "R35": (16.8, 32.0, 180),
    "R29": (4.0, 22.7, 180), "Q6": (5.2, 26.5, 0), "D9": (5.2, 30.6, 0), "R30": (10.5, 30.5, 0),
    # blocco gelo
    "U5": (28.0, 27.5, 0), "C28": (22.1, 26.9, 180), "C29": (30.0, 23.3, 180),
    "R40": (21.4, 33.0, 180), "R41": (25.3, 33.0, 0), "R43": (29.2, 33.0, 180), "R39": (21.4, 36.5, 180), "R44": (25.3, 36.5, 0), "R42": (29.2, 36.5, 0),
    "R38": (21.4, 40.0, 0), "R45": (25.3, 40.0, 0), "R46": (29.2, 40.0, 0), "Q11": (22.6, 43.2, 180), "R37": (16.6, 43.2, 0), "JP9": (17.0, 35.6, 0),
    # LDO
    "F1": (36.34, 27.0, 270), "C1": (36.5, 40.5, 270), "C2": (31.5, 42.5, 270), "R51": (27.5, 43.2, 270), "TP1": (39.2, 36.0, 0),
    "U2": (31.8, 51.5, 0), "C3": (37.0, 55.5, 270), "JP1": (41.2, 57.9, 0), "TP2": (45.2, 58.5, 0), "TP4": (22.0, 47.5, 0),
    # accanto alla DevKit
    "C17": (51.0, 58.0, 270), "C5": (55.3, 58.9, 0), "R27": (55.6, 61.7, 0), "R28": (59.5, 61.7, 0), "C25": (55.6, 63.9, 0), "R12": (62.5, 58.3, 0), "C12": (65.6, 61.7, 0),
    "J18": (76.0, 58.5, 90), "SW1": (89.0, 58.3, 0),
    # fila C: riposo SPI, interruttore 3V3_SW, pull-up opzionale
    "R18": (39.2, RC, 270), "R19": (42.6, RC, 270), "R20": (46.0, RC, 270), "R2": (49.4, RC, 270), "R3": (53.0, RC, 270),
    "Q2": (56.6, 68.4, 0), "Q3": (56.6, 75.1, 0), "R4": (64.8, RC, 270), "R5": (68.5, RC, 270), "D11": (72.6, 65.2, 270),
    "C7": (78.2, 70.5, 0), "C8": (76.0, 75.5, 0), "JP4": (88.6, 71.5, 90), "TP3": (97.2, 85.0, 0),
    # fila B: serie, pull-up, filtri
    "R14": (48.0, RB, 270), "R13": (51.7, RB, 270), "R16": (55.4, RB, 270), "R15": (59.1, RB, 270), "R17": (62.8, RB, 270),
    "R21": (66.5, RB, 270), "C11": (70.2, RB, 270), "R8": (74.0, RB, 270), "R9": (77.7, RB, 270), "C9": (81.4, RB, 270),
    "R11": (85.2, RB, 270), "R10": (88.9, RB, 270), "C10": (92.8, RB, 270),
    # fila A: diodi ESD, condensatori e ponticelli GND accanto alle prese
    "C13": (12.0, 98.5, 270), "D3": (19.5, 101.0, 0), "C14": (26.0, 97.0, 270), "D4": (33.5, 101.0, 0), "C15": (41.0, RA, 270), "D5": (48.5, 99.0, 0), "C16": (54.5, RA, 270),
    "JP2": (59.5, RA, 0), "D1": (71.5, 99.0, 0), "JP3": (78.5, RA, 0), "D2": (89.5, 99.0, 0),
    # radio: ANT (pin 9) verso il bordo sinistro
    "U6": (25.6, 80.0, 180), "C30": (14.0, 74.04, 270), "R47": (10.6, 73.0, 180), "C31": (7.6, 74.04, 270), "R48": (4.5, 72.0, 90), "R49": (4.5, 74.0, 270),
    "J27": (4.5, 67.4, 90), "J28": (4.5, 80.3, 90), "C6": (12.5, 81.0, 270), "C4": (10.5, 91.5, 0),
}
for _i, _r in enumerate(("J11", "J12", "J13", "J14", "J15", "J16")):
    PLACE[_r] = (RJC[_i] + 2.55, RJY, 0)

# Piste posate a mano (bloccate prima di Freerouting): rete, strato, larghezza, punti
Y0 = 73.0                                           # asse della linea d'antenna
RFW = 1.42
PISTE = [
    ("/PV_P", F, 2.0, [(84.32, 4.9), (84.32, 8.6), (85.0, 9.2), (94.6, 9.2), (95.1, 9.7), (95.1, 15.6)]),
    ("/VPS", F, 2.0, [(86.7, 16.55), (92.5, 16.55)]),
    ("/VPV", F, 2.0, [(83.7, 17.5), (82.0, 16.6), (81.1, 15.2), (81.1, 7.4)]), ("/VPV", F, 1.4, [(81.1, 7.05), (78.9, 7.05)]), ("/VPV", F, 1.6, [(81.1, 12.0), (79.9, 12.0)]),
    ("/VPV", F, 2.0, [(82.0, 16.6), (79.8, 18.2)]), ("/VPV", F, 1.0, [(79.8, 18.2), (84.15, 21.0)]),
    ("/VPV", F, 1.0, [(79.8, 18.2), (79.8, 23.9), (78.36, 25.34), (72.9, 25.34), (70.5, 25.54)]), ("/VPV", F, 0.5, [(70.5, 25.54), (70.5, 27.85), (69.3, 29.05), (67.0, 29.05), (67.0, 27.45)]),
    ("/BUCK_D", F, 1.8, [(72.0, 8.0), (75.8, 8.0)]),
    ("/BUCK_SW", F, 3.0, [(62.45, 9.3), (66.9, 9.3)]), ("/BUCK_SW", F, 3.2, [(66.9, 8.7), (66.9, 11.4)]), ("/BUCK_SW", F, 0.8, [(66.2, 12.0), (65.4, 13.4), (65.4, 15.1)]),
    ("/CSP", F, 2.0, [(52.55, 9.0), (52.4, 11.5), (50.9, 13.3), (49.95, 13.6)]),
    ("/CHG_OUT", F, 2.0, [(46.5, 4.9), (46.5, 10.5), (45.95, 13.6), (45.8, 16.3)]), ("/CHG_OUT", F, 2.0, [(45.8, 13.6), (42.14, 14.0), (41.9, 15.8), (41.0, 17.4), (40.0, 19.3)]),
    # misura in Kelvin sui bordi interni di R1
    ("/CHG_OUT", F, 0.3, [(46.9, 13.6), (47.5, 13.9), (47.5, 15.6)]), ("/CHG_OUT", B, 0.3, [(47.5, 15.6), (47.5, 17.2), (55.4, 25.1), (61.4, 25.1)]), ("/CHG_OUT", F, 0.3, [(61.4, 25.1), (65.0, 25.1), (65.0, 27.45)]),
    ("/CSP", F, 0.3, [(48.9, 13.6), (48.35, 13.9), (48.35, 14.9), (48.75, 15.4)]), ("/CSP", B, 0.3, [(48.75, 15.4), (48.75, 16.7), (55.95, 23.9), (61.4, 23.9)]), ("/CSP", F, 0.3, [(61.4, 23.9), (66.0, 23.9), (66.0, 27.45)]),
    ("/DRV", F, 0.5, [(68.0, 27.45), (68.0, 24.6)]), ("/DRV", B, 0.5, [(68.0, 24.6), (78.3, 14.3), (78.3, 10.25)]), ("/DRV", F, 0.5, [(78.3, 10.25), (78.3, 8.95)]),
    # masse del buck sullo stesso rame
    ("GND", F, 1.6, [(42.5, 19.3), (45.9, 19.66)]), ("GND", F, 2.0, [(45.9, 19.66), (50.0, 17.9)]), ("GND", F, 3.0, [(50.0, 17.9), (76.5, 17.9)]), ("GND", F, 3.0, [(74.4, 12.3), (74.4, 17.9)]), ("GND", F, 1.8, [(72.0, 12.0), (76.7, 12.0)]),
    ("GND", F, 0.5, [(67.0, 21.55), (67.0, 18.2)]), ("GND", F, 0.8, [(55.96, 21.4), (55.96, 18.2)]),
    # nodo POW, INA3221, batteria
    ("/POW", F, 2.0, [(31.26, 4.9), (31.5, 7.0), (31.5, 17.7)]), ("/POW", F, 2.0, [(26.5, 11.2), (31.5, 11.2)]), ("/POW", B, 1.6, [(31.5, 14.0), (31.5, 17.7)]), ("/POW", B, 1.4, [(31.5, 15.85), (37.75, 15.85), (39.6, 14.0)]),
    ("/VBAT_IN", F, 2.0, [(36.34, 4.9), (36.34, 27.0)]), ("/VBAT_IN", F, 1.6, [(34.04, 17.7), (36.34, 17.7)]),
    ("/BAT_P", B, 2.0, [(14.5, 5.0), (14.5, 7.6), (15.6, 8.7), (40.3, 8.7), (41.42, 7.6), (41.42, 4.9)]), ("/BAT_P", B, 2.0, [(34.04, 8.7), (34.04, 13.6)]),
    ("/BAT_N", F, 2.0, [(12.0, 5.0), (11.0, 7.4), (10.0, 8.6), (10.0, 11.3)]), ("/BAT_N", F, 2.0, [(10.0, 10.0), (6.0, 13.0)]), ("/BAT_N", F, 1.6, [(6.2, 9.6), (9.6, 9.6)]),
    ("/BAT_M", F, 2.0, [(10.95, 14.6), (10.95, 17.4)]),
    ("/P_N", F, 2.0, [(11.9, 20.8), (11.9, 23.2)]), ("/P_N", F, 2.0, [(11.9, 22.9), (7.9, 22.9)]), ("/P_N", B, 2.0, [(7.9, 22.9), (7.9, 18.6), (6.0, 16.4), (6.0, 15.54)]),
    ("/P_N", F, 0.5, [(11.9, 20.5), (13.9, 20.5)]),
    ("GND", F, 2.0, [(12.85, 26.9), (12.85, 31.6)]),
    ("GND", F, 0.8, [(60.3, 58.9), (60.5, 61.7)]),
    # antenna, 50 ohm
    ("/RF_ANT", F, RFW, [(17.5, Y0), (11.6, Y0)]), ("/RF_OUT", F, RFW, [(9.6, Y0), (4.5, Y0)]), ("/RF_UFL", F, RFW, [(4.5, 71.0), (4.5, 69.4)]), ("/RF_SMA", F, RFW, [(4.5, 75.0), (4.5, 80.3)]),
]
VIE = [("/CHG_OUT", 47.5, 15.6), ("/CHG_OUT", 61.4, 25.1), ("/CSP", 48.75, 15.4), ("/CSP", 61.4, 23.9), ("/DRV", 68.0, 24.6), ("/DRV", 78.3, 10.25)]
VIE_GND = [(53.2, 18.7), (57.4, 18.9), (61.5, 18.7), (66.0, 18.7), (71.0, 18.7), (73.6, 14.0), (75.3, 14.0), (74.4, 16.0), (12.85, 29.2), (12.3, 32.0), (13.6, 32.0),
           # lungo la linea d'antenna e attorno al modulo
           (2.6, 70.9), (6.4, 70.9), (9.0, 71.5), (12.4, 71.5), (15.2, 71.0), (9.9, 74.9), (12.2, 75.6), (2.4, 73.4), (6.0, 76.6), (14.6, 77.4),
           (20.5, 74.0), (25.6, 74.0), (30.5, 74.0), (20.5, 80.0), (25.6, 80.0), (30.5, 80.0), (20.5, 86.0), (25.6, 86.0), (30.5, 86.0)]

# serigrafia: testo, x, y, altezza, rotazione, giustificazione (l, c, r)
SILK = [
    ("WeatherStation v3.0", 1.6, 57.2, 1.8, 0, "l"), ("2026-12  progettata, non validata", 1.6, 59.4, 1.0, 0, "l"),
    ("BATTERIA", 16.8, 9.4, 1.2, 0, "c"), ("-", 8.4, 5.6, 1.5, 0, "c"), ("+", 18.4, 6.0, 1.5, 0, "c"),
    ("NTC", 23.0, 8.8, 1.0, 0, "c"),
    ("POW", 31.26, 11.5, 1.0, 0, "c"), ("CH1", 36.34, 11.5, 1.0, 0, "c"), ("CH2", 41.42, 11.5, 1.0, 0, "c"), ("CH3", 46.5, 11.5, 1.0, 0, "c"),
    ("+", 84.32, 11.4, 1.3, 0, "c"), ("-", 89.4, 11.4, 1.3, 0, "c"), ("PANNELLO max 28V", 90.2, 12.95, 1.0, 0, "c"), ("CARICA", 89.0, 28.2, 1.0, 0, "c"), ("PIENA", 94.4, 28.2, 1.0, 0, "c"),
    ("ANTENNA PRIMA", 8.0, 64.3, 1.0, 0, "l"), ("DI ACCENDERE", 8.0, 65.9, 1.0, 0, "l"), ("RFM95W 868 MHz", 25.6, 69.9, 1.0, 0, "c"),
    ("JP5 JP6 JP7 solo", 38.6, 24.0, 1.0, 0, "l"), ("senza INA3221", 38.6, 25.4, 1.0, 0, "l"), ("JP8 NO PROT.", 2.6, 15.6, 1.0, 90, "c"), ("JP9 NO GELO", 14.4, 36.8, 1.0, 90, "c"),
    ("BAT_N", 7.9, 8.7, .8, 0, "l"), ("P_N", 7.9, 25.2, 1.0, 0, "c"), ("POW", 23.4, 11.2, 1.0, 0, "c"), ("VPV", 84.15, 23.2, 1.0, 0, "r"),
    ("JP1 ALIMENTAZIONE", 1.6, 50.2, 1.0, 0, "l"), ("chiuso: da PCB, J5 TOLTO", 1.6, 51.8, 1.0, 0, "l"),
    ("aperto: da USB, J5 montato", 1.6, 53.4, 1.0, 0, "l"), ("MAI chiuso + J5 + USB", 1.6, 55.0, 1.0, 0, "l"),
    ("VBAT", 39.2, 33.8, 1.0, 0, "c"), ("3V3", 45.2, 56.2, 1.0, 0, "c"), ("3V3_SW", 97.2, 80.6, 1.0, 90, "c"), ("GND", 22.0, 49.7, 1.0, 0, "c"),
    ("J18 ESPANS.", 86.1, 61.8, 1.0, 90, "c"),
    ("GND", 76.0, 60.6, 1.0, 90, "r"), ("IO11", 78.54, 60.6, 1.0, 90, "r"), ("3V3_SW", 81.08, 60.6, 1.0, 90, "r"), ("3V3", 83.62, 60.6, 1.0, 90, "r"),
    ("RESET CONFIG", 98.8, 65.3, 1.0, 0, "r"), ("premi 3 s", 98.8, 66.9, 1.0, 0, "r"),
    ("JP4 PULL-UP ANEMO", 98.8, 68.9, 1.0, 0, "r"), ("1", 86.4, 71.5, 1.0, 0, "c"),
    ("1-2 = 3V3 fisso", 85.1, 73.95, 1.0, 0, "l"), ("2-3 = 3V3_SW", 85.1, 75.35, 1.0, 0, "l"), ("aperto = interno", 85.1, 76.75, 1.0, 0, "l"),
    ("R10 NON", 95.0, 92.4, 1.0, 0, "c"), ("MONTATA", 95.0, 93.9, 1.0, 0, "c"),
    ("JP2 GND PIOGGIA", 60.5, 93.0, 1.0, 0, "c"), ("RJ p.2", 61.7, RA + 1.27, 1.0, 0, "l"), ("RJ p.3", 61.7, RA + 3.81, 1.0, 0, "l"),
    ("JP3 GND ANEMO", 80.3, 93.0, 1.0, 0, "c"), ("RJ p.2", 80.7, RA + 1.27, 1.0, 0, "l"), ("RJ p.3", 80.7, RA + 3.81, 1.0, 0, "l"),
] + [(t, c, 105.9, 1.3, 0, "c") for c, t in zip(RJC, ("J11 BME280", "J12 INA3221", "J13 AS5600", "J14 TERRENO", "J15 PIOGGIA", "J16 ANEMOM."))]
POTENZA = {"/PV_P", "/VPS", "/VPV", "/BUCK_D", "/BUCK_SW", "/CSP", "/CHG_OUT", "/POW", "/BAT_P", "/BAT_N", "/BAT_M", "/P_N", "/VBAT_IN"}
HIDE_REF = {"D12", "D13", "H1", "H2", "H3", "H4", "J11", "J12", "J13", "J14", "J15", "J16", "J18", "TP1", "TP2", "TP3", "TP4", "TP5", "TP6", "TP7", "TP8", "JP8", "JP9"}      # nome gia' scritto accanto
REF_FIRST = {"R25": (97.6, 16.0, 0, .8), "Q5": (93.6, 18.25, 0, .8), "D8": (89.9, 21.2, 90, .8), "C19": (81.6, 12.35, 90, .8), "D7": (74.9, 12.0, 90, .8),
             "C17": (47.6, 59.2, 90, .8), "C5": (57.8, 56.65, 0, .8), "R27": (52.3, 63.1, 0, .8), "R31": (26.5, 21.4, 0, .8), "R40": (21.4, 31.3, 0, .8),
             "Q9": (15.6, 30.0, 0, .8), "R35": (18.2, 30.0, 0, .8)}

# Regole aggiuntive (weatherstation.kicad_dru): il piano GND sta a 2 mm dal negativo della cella
DRU = """(version 1)
(rule "GND lontano dal negativo della cella"
  (condition "(A.NetName == '/BAT_N' || A.NetName == '/BAT_M' || A.NetName == '/P_N') && B.Type == 'Zone' && B.NetName == 'GND'")
  (constraint clearance (min 2mm)))
"""


class Box:
    def __init__(self, l, t, r, b):
        self.l, self.t, self.r, self.b = l, t, r, b

    def hit(self, o, m=0.0):
        return self.l < o.r + m and o.l < self.r + m and self.t < o.b + m and o.t < self.b + m


def bbox(it):
    b = it.GetBoundingBox()
    return Box(tomm(b.GetLeft()) - OX, tomm(b.GetTop()) - OY, tomm(b.GetRight()) - OX, tomm(b.GetBottom()) - OY)


def add_text(board, t, x, y, size, rot, just):
    s = pcbnew.PCB_TEXT(board)
    s.SetText(t); s.SetLayer(pcbnew.F_SilkS); s.SetPosition(V(x, y))
    s.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size))); s.SetTextThickness(mm(round(max(0.15, size * 0.15), 3)))
    s.SetHorizJustify({"l": pcbnew.GR_TEXT_H_ALIGN_LEFT, "c": pcbnew.GR_TEXT_H_ALIGN_CENTER, "r": pcbnew.GR_TEXT_H_ALIGN_RIGHT}[just])
    s.SetTextAngle(pcbnew.EDA_ANGLE(rot, pcbnew.DEGREES_T))
    board.Add(s)
    return s


def zone(board, name, rect, net=None, keepout=False, layers=(F, B), tracks=False, solo_piste=False):
    z = pcbnew.ZONE(board)
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    z.SetZoneName(name)
    x0, y0, x1, y1 = rect
    o = z.Outline(); o.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        o.Append(V(x, y))
    if solo_piste:                                  # vietate le piste, ammessi piano GND e via di massa
        z.SetIsRuleArea(True); z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(False); z.SetDoNotAllowZoneFills(False)
        z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
    elif keepout:
        z.SetIsRuleArea(True)
        z.SetDoNotAllowTracks(not tracks); z.SetDoNotAllowVias(not tracks); z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
    else:
        z.SetNet(net); z.SetLocalClearance(mm(0.25)); z.SetMinThickness(mm(0.3))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.4)); z.SetThermalReliefSpokeWidth(mm(0.6))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    board.Add(z)
    return z


def rame_potenza(board):
    """Rame per il calore di D6 e Q4, limitato perche' il nodo commuta; priorita' sul piano GND."""
    for net, rect in (("/BUCK_D", (70.3, 3.2, 76.7, 8.9)),):
        z = zone(board, "calore" + net.replace("/", "_"), rect, board.FindNet(net), layers=(F,))
        z.SetLocalClearance(mm(0.3)); z.SetAssignedPriority(2); z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)


def posa(board):
    """Piste e via posate a mano. Restituisce le chiavi (rete, strato, estremi) di cio' che ha aggiunto."""
    for net, layer, w, pts in PISTE:
        for a, b in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(V(*a)); t.SetEnd(V(*b)); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(board.FindNet(net)); t.SetLocked(True)
            assert t.GetNetCode() > 0, net
            board.Add(t)
    for net, x, y in VIE + [("GND", *p) for p in VIE_GND]:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(V(x, y)); v.SetWidth(mm(0.8 if net == "GND" else 0.7)); v.SetDrill(mm(0.4 if net == "GND" else 0.3)); v.SetLayerPair(F, B); v.SetNet(board.FindNet(net)); v.SetLocked(True)
        board.Add(v)


def place_refs(board, fps):
    """Sceglie per ogni riferimento una posizione libera attorno al componente."""
    pads = [bbox(p) for f in fps.values() for p in f.Pads()]
    bodies = {r: Box(*[tomm(v) for v in (c.GetLeft(), c.GetTop(), c.GetRight(), c.GetBottom())]) for r, f in fps.items()
              for c in [f.GetCourtyard(F_CY).BBox()]}
    for b in bodies.values():
        b.l -= OX; b.r -= OX; b.t -= OY; b.b -= OY
    taken = [bbox(d) for d in board.GetDrawings() if d.GetLayer() == pcbnew.F_SilkS]
    taken += [bbox(g) for f in fps.values() for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_SilkS and isinstance(g, pcbnew.PCB_TEXT)]
    bad = []
    for r, f in sorted(fps.items(), key=lambda q: q[0] not in REF_FIRST):
        t = f.Reference()
        t.SetTextSize(pcbnew.VECTOR2I(mm(1), mm(1))); t.SetTextThickness(mm(0.15)); t.SetKeepUpright(True)
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        if r in HIDE_REF:
            t.SetVisible(False); continue
        if r == "U1":
            taken.append(bbox(t)); continue
        c = bodies[r]
        cx, cy = (c.l + c.r) / 2, (c.t + c.b) / 2
        cand = []
        for h, g in ((1.0, .75), (1.0, 1.0), (1.0, 1.4), (.8, .62), (.8, .9), (.8, 1.3), (.8, 1.8), (.8, 2.4)):
            w = len(r) * 0.95 * h
            k = lambda a, b: [a + (b - a) * i / 8 for i in (4, 3, 5, 2, 6, 1, 7, 0, 8)]       # dal centro verso gli estremi
            cand += [(h, x, y, 0) for y in (c.t - g, c.b + g) for x in k(c.l, c.r)]
            cand += [(h, x, y, 90) for x in (c.r + g, c.l - g) for y in k(c.t, c.b)]
            cand += [(h, x, y, 0) for x in (c.r + w / 2 + g - .4, c.l - w / 2 - g + .4) for y in k(c.t, c.b)]
        if r in REF_FIRST:
            x, y, a, h = REF_FIRST[r]; cand.insert(0, (h, x, y, a))
        for h, x, y, a in cand:
            t.SetTextSize(pcbnew.VECTOR2I(mm(h), mm(h)))
            t.SetTextAngle(pcbnew.EDA_ANGLE(a, pcbnew.DEGREES_T)); t.SetPosition(V(x, y))
            q = bbox(t)
            if q.l < .5 or q.t < .5 or q.r > W - .5 or q.b > H - .5:
                continue
            if any(q.hit(o, .1) for o in taken) or any(q.hit(o, .15) for o in pads) or any(q.hit(o) for k, o in bodies.items() if k != r):
                continue
            taken.append(q); break
        else:
            bad.append(r)
    if bad:
        print("riferimenti senza posto libero:", bad)
    return bad


F_CY = pcbnew.F_CrtYd


def piazza(netxml, dsn):
    root = ET.parse(netxml).getroot()
    PCB.unlink(missing_ok=True)
    board = pcbnew.NewBoard(str(PCB))
    ds = board.GetDesignSettings()
    ds.SetBoardThickness(mm(1.6)); ds.SetAuxOrigin(V(0, H)); ds.SetGridOrigin(V(0, H))
    tb = board.GetTitleBlock()
    tb.SetTitle("WeatherStation - stazione meteo LoRa ESP32-C6"); tb.SetRevision("3.0"); tb.SetDate("2026-12-29")
    tb.SetComment(0, "Generato da hardware/scripts/gen_pcb.py: non modificare a mano")

    nets = {}
    for n in root.iter("net"):
        ni = pcbnew.NETINFO_ITEM(board, n.get("name")); board.Add(ni)
        for nd in n.iter("node"):
            nets[(nd.get("ref"), nd.get("pin"))] = ni
    fps = {}
    for c in root.iter("comp"):
        ref = c.get("ref")
        lib, name = c.findtext("footprint").split(":")
        path = HW / "lib" if lib == "WeatherStation" else SHARE / "footprints"
        fp = pcbnew.FootprintLoad(str(path / f"{lib}.pretty"), name)
        x, y, rot = PLACE[ref]
        fp.SetFPID(pcbnew.LIB_ID(lib, name)); fp.SetReference(ref); fp.SetValue(c.findtext("value"))
        fp.SetPath(pcbnew.KIID_PATH("/" + c.findtext("tstamps").split()[0]))
        fp.SetField("Datasheet", c.findtext("datasheet") or "")
        fp.SetField("Description", c.findtext("description") or "")
        for f in c.iter("field"):
            if f.get("name") not in ("Footprint", "Datasheet", "Description"):
                fp.SetField(f.get("name"), f.text or "")
        for f in fp.GetFields():
            if not f.IsReference() and not f.IsValue():
                f.SetVisible(False)
        props = {p.get("name") for p in c.iter("property")}
        fp.SetDNP("dnp" in props); fp.SetExcludedFromBOM("exclude_from_bom" in props)
        board.Add(fp)
        fp.SetPosition(V(x, y)); fp.SetOrientationDegrees(rot)
        for p in fp.Pads():
            if (ref, p.GetNumber()) in nets:
                p.SetNet(nets[(ref, p.GetNumber())])
        fps[ref] = fp
    assert set(PLACE) == set(fps), set(PLACE) ^ set(fps)

    edge = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
    edge.SetLayer(pcbnew.Edge_Cuts); edge.SetStart(V(0, 0)); edge.SetEnd(V(W, H)); edge.SetWidth(mm(0.1)); board.Add(edge)
    # sotto il modulo radio nessuna pista sullo strato superiore; sotto modulo e linea d'antenna massa intera su quello inferiore
    zone(board, "radio_sopra", (20.0, 71.8, 31.2, 88.2), layers=(F,), solo_piste=True)
    zone(board, "radio_sotto", (0.6, 65.6, 34.6, 89.0), layers=(B,), solo_piste=True)
    zone(board, "piazzole_radio", (14.9, 84.2, 15.6, 88.4), layers=(F,), solo_piste=True)      # DIO0 passa largo dalle piazzole
    zone(board, "massa_jp9", (15.2, 36.9, 18.8, 40.4), layers=(B,), solo_piste=True)           # posto per i raggi termici di JP9
    for n, q in (("sx", (0, 0, .9, H)), ("dx", (W - .9, 0, W, H)), ("su", (0, 0, W, .9)), ("giu", (0, H - .9, W, H))):
        zone(board, "bordo_" + n, q, solo_piste=True)
    zone(board, "buck_sotto", (53.0, 0.6, 72.4, 19.5), layers=(B,), solo_piste=True)
    zone(board, "antenna_devkit_margine", (41.6, 32.4, 48.0, 53.0), keepout=True)
    zone(board, "batteria_senza_gnd", (9.0, 0.5, 17.6, 8.0), keepout=True, tracks=True)
    gnd = board.FindNet("GND")
    for l, n in ((F, "GND_F"), (B, "GND_B")):
        zone(board, n, (0.5, 0.5, W - 0.5, H - 0.5), gnd, layers=(l,))
    rame_potenza(board)
    posa(board)
    (HW / f"{PROJ}.kicad_dru").write_text(DRU, encoding="utf8", newline="\n")
    for t in SILK:
        add_text(board, *t)
    for t, y in (("WeatherStation v3.0", 38.0), ("lato saldature", 41.0)):
        s = add_text(board, t, 14, y + 22, 1.5, 0, "c"); s.SetLayer(pcbnew.B_SilkS); s.SetMirrored(True)
    # quota di controllo per la stampa 1:1 (solo Dwgs.User)
    for a, b in (((0, -4), (100, -4)), ((0, -5.5), (0, -2.5)), ((100, -5.5), (100, -2.5))):
        g = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT); g.SetLayer(pcbnew.Dwgs_User); g.SetWidth(mm(0.15)); g.SetStart(V(*a)); g.SetEnd(V(*b)); board.Add(g)
    s = add_text(board, "stampa 1:1: questa linea misura 100,0 mm", 50, -6, 2, 0, "c"); s.SetLayer(pcbnew.Dwgs_User)
    bad = place_refs(board, fps)
    for f in fps.values():          # valore sotto il corpo: si legge durante il montaggio, poi il pezzo lo copre
        n = str(f.GetFPID().GetLibItemName())
        if n.startswith(("R_Axial", "C_Disc", "L_12x12")):
            a, b = [bbox(p) for p in f.Pads()][:2]
            disc = n.startswith("C_Disc")
            add_text(board, f.GetValue().rstrip("F") if disc else f.GetValue(), (a.l + b.r + b.l + a.r) / 4, (a.t + a.b + b.t + b.b) / 4, .8 if disc else 1.0, 0 if abs(a.t - b.t) < .1 else 90, "c")
    board.BuildConnectivity()
    pcbnew.SaveBoard(str(PCB), board)
    ok = pcbnew.ExportSpecctraDSN(board, str(dsn))
    print(f"piazzati {len(fps)} footprint, DSN: {ok}")
    return 0 if ok and not bad else 1


def cuci_gnd(board, passo=7.0):
    """Unisce i due piani di massa con via regolari, dove entrambi hanno rame pieno, partendo dalle isole."""
    import math
    fill = {z.GetLayer(): z.GetFilledPolysList(z.GetLayer()) for z in board.Zones() if not z.GetIsRuleArea() and z.GetNetname() == "GND"}
    items = [bbox(p) for f in board.GetFootprints() for p in f.Pads()]
    silk = [bbox(d) for d in board.GetDrawings() if d.GetLayer() == pcbnew.F_SilkS]
    silk += [bbox(g) for f in board.GetFootprints() for g in [*f.GraphicalItems(), f.Reference()] if g.GetLayer() == pcbnew.F_SilkS and isinstance(g, pcbnew.PCB_TEXT)]
    have = [(tomm(t.GetPosition().x) - OX, tomm(t.GetPosition().y) - OY) for t in board.GetTracks() if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND"]
    have += [(tomm(p.GetPosition().x) - OX, tomm(p.GetPosition().y) - OY) for f in board.GetFootprints() for p in f.Pads() if p.GetNetname() == "GND" and p.HasHole()]

    ring = [(0, 0)] + [(.7 * math.cos(k * math.pi / 4), .7 * math.sin(k * math.pi / 4)) for k in range(8)]
    # contorni come liste di punti: il confronto in Python puro e' molto piu' rapido delle chiamate a pcbnew
    poly = {l: [[(tomm(o.CPoint(k).x) - OX, tomm(o.CPoint(k).y) - OY) for k in range(o.PointCount())] for o in (ps.Outline(i) for i in range(ps.OutlineCount()))] for l, ps in fill.items()}
    lim = {l: [(min(p[0] for p in q), min(p[1] for p in q), max(p[0] for p in q), max(p[1] for p in q)) for q in poly[l]] for l in poly}

    def dentro(q, x, y):
        c = False
        for (x0, y0), (x1, y1) in zip(q, q[1:] + q[:1]):
            if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0:
                c = not c
        return c

    def pieno(l, x, y):
        return any(b[0] < x < b[2] and b[1] < y < b[3] and all(dentro(q, x + dx, y + dy) for dx, dy in ring) for q, b in zip(poly[l], lim[l]))
    n = 0
    for j in range(int(H) - 1):
        for i in range(int(W) - 1):
            x, y = 1.0 + i, 1.0 + j
            if 0.6 < x < 31 and 65.6 < y < 88.4 or any(math.dist((x, y), c) < passo for c in have):
                continue
            q = Box(x - .4, y - .4, x + .4, y + .4)
            if any(q.hit(o, .3) for o in items) or any(q.hit(o, .05) for o in silk) or not (pieno(F, x, y) and pieno(B, x, y)):
                continue
            v = pcbnew.PCB_VIA(board)
            v.SetPosition(V(x, y)); v.SetWidth(mm(0.8)); v.SetDrill(mm(0.4)); v.SetLayerPair(F, B); v.SetNet(board.FindNet("GND"))
            board.Add(v); have.append((x, y)); n += 1
    print("via GND aggiunte:", n)


def sbroglia(ses):
    board = pcbnew.LoadBoard(str(PCB))
    ok = pcbnew.ImportSpecctraSES(board, str(ses))
    # Freerouting puo' restituire anche le piste bloccate: si tolgono tutte e si riposano da PISTE
    mie = set()
    for net, layer, w, pts in PISTE:
        for a, b in zip(pts, pts[1:]):
            mie.add((net, layer, *sorted([(round(a[0], 2), round(a[1], 2)), (round(b[0], 2), round(b[1], 2))])))
    via = {(round(x, 2), round(y, 2)) for _, x, y in VIE} | {(round(x, 2), round(y, 2)) for x, y in VIE_GND}
    P = lambda p: (round(tomm(p.x) - OX, 2), round(tomm(p.y) - OY, 2))
    for t in list(board.GetTracks()):
        dup = P(t.GetPosition()) in via if t.GetClass() == "PCB_VIA" else (t.GetNetname(), t.GetLayer(), *sorted([P(t.GetStart()), P(t.GetEnd())])) in mie
        if t.IsLocked() or dup or t.GetNetname().startswith("/RF_"):
            board.Delete(t)
    posa(board)
    board.BuildConnectivity()
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    cuci_gnd(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.BuildConnectivity()
    pcbnew.SaveBoard(str(PCB), board)
    tr = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
    print(f"SES: {ok}, piste {len(tr)}, via {len(board.GetTracks()) - len(tr)}, collegamenti mancanti {board.GetConnectivity().GetUnconnectedCount(False)}")
    return 0 if ok else 1


def raggi(pads):
    """Pad GND che il DRC trova con un solo raggio termico: fori, raggi ruotati di 30 gradi; SMD, collegamento pieno."""
    board = pcbnew.LoadBoard(str(PCB))
    todo = set(pads)
    for f in board.GetFootprints():
        for p in f.Pads():
            if f"{tomm(p.GetPosition().x):.3f},{tomm(p.GetPosition().y):.3f}" in todo:
                if p.HasHole():
                    if p.GetThermalSpokeAngleDegrees() % 45:      # la rotazione non e' bastata: raggi da 0,4 mm e spazio di 0,3 mm
                        p.SetLocalThermalSpokeWidthOverride(mm(0.4)); p.SetThermalGap(mm(0.3))
                    p.SetThermalSpokeAngleDegrees((p.GetThermalSpokeAngleDegrees() + 30) % 90)
                else:               # SMD con un solo raggio: collegamento pieno, si salda comunque a mano
                    p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
                print("collegamento al piano:", f.GetReference(), p.GetNumber(), "raggi ruotati" if p.HasHole() else "pieno")
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(PCB), board)
    return 0


if __name__ == "__main__":
    cmd, args = sys.argv[1], sys.argv[2:]
    sys.exit({"piazza": lambda: piazza(*args), "sbroglia": lambda: sbroglia(*args), "raggi": lambda: raggi(args)}[cmd]())
