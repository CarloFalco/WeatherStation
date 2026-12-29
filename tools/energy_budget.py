#!/usr/bin/env python3
"""Energy budget of the weather station (requirement SYS-04).

Reads currents/durations (each with its source) from tools/energy_budget.yaml and the
battery/interval from config/parametri.yaml. Computes the charge per cycle by phase, the
quiescent current, mAh/day and the autonomy, for the nominal case and the worst case.

Exit code 1 if the NOMINAL case violates the limits of docs/spec/01-elettronica.md
(rest <= 80 uA, cycle <= 90 mAs, total <= 5.5 mAh/day), the 12 months of SYS-04 or the EU868 1%
duty cycle. The worst case, the extra cases (self-discharge, anemometer resting with the reed
closed) and the variants are only reported.

Dependencies: Python 3 stdlib + pyyaml.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
DATA_FILE = ROOT / "tools" / "energy_budget.yaml"
PARAMS_FILE = ROOT / "config" / "parametri.yaml"
DAYS_PER_MONTH = 30.4375
# Items of "correnti_ma" that flow all the time, as seen by the battery.
REST_ITEMS = ("esp_deep_sleep", "mcp1700_iq", "sx1276_sleep", "caricatore_quiescente", "ina3221_ingressi_spenta",
              "bjt_spenti", "diodi_bav99", "comando_q1", "diodi_caricatore", "diodi_protezione", "mosfet_gate",
              "condensatori_perdita", "protezione_cella", "protezione_interna_cella")


def toa_s(payload_bytes: int, r: dict) -> float:
    """LoRa time-on-air in seconds, Semtech SX1276 datasheet (section 4.1.1.6) formula."""
    sf, bw = r["sf"]["v"], r["bw_hz"]["v"]
    cr, crc, ih = r["cr"]["v"], r["crc"]["v"], 0 if r["header_esplicito"]["v"] else 1
    de = 1 if (2**sf / bw) > 0.016 else 0  # low data rate optimisation (not at SF7/125k)
    tsym = 2**sf / bw
    t_preamble = (r["preambolo"]["v"] + 4.25) * tsym
    num = 8 * payload_bytes - 4 * sf + 28 + 16 * crc - 20 * ih
    n_payload = 8 + max(math.ceil(num / (4 * (sf - 2 * de))) * (cr + 4), 0)
    return t_preamble + n_payload * tsym


@dataclass
class Scenario:
    name: str
    payload_bytes: int
    n_tx: int                    # transmissions per cycle (1 = no retry)
    ack_full_windows: bool       # True: every ACK window runs to the full 600 ms
    reed_stuck: bool             # RAIN closed all the time, ANEMO during the wind window
    rain_pulses_day: int
    wind_hz: float               # anemometer pulses per second during the sampling window
    worst_currents: bool = False  # "peggiore" value of the currents that have one (25 C)
    anemo_stuck: bool = False    # anemometer at rest on the magnet during the wind window
    self_discharge_pct_month: float = 0.0
    fault_resets_day: float = 0.0  # watchdog resets caused by a phase that hangs (D-033)
    radio_skipped: bool = False    # the faulty phase is the radio: no transmission
    sensors_off_during_wind: bool = False
    cpu_active_during_radio: bool = False
    phases: dict = field(default_factory=dict)   # name -> mAs
    notes: dict = field(default_factory=dict)


def load():
    data = yaml.safe_load(DATA_FILE.read_text(encoding="utf-8"))
    params = yaml.safe_load(PARAMS_FILE.read_text(encoding="utf-8"))
    return data, params


def switch_drive_ma(sw: dict) -> float:
    """Drive current of the BJT high-side switch when ON (spec 01 topology)."""
    v = lambda k: sw[k]["v"]
    i_npn_base = (v("v_alim") - v("vbe")) / v("r_base_npn")
    i_r4k7 = (v("v_alim") - v("vbe") - v("vce_sat")) / v("r_collettore_pnp")
    return (i_npn_base + i_r4k7) * 1000.0


def compute(sc: Scenario, d: dict, params: dict) -> dict:
    worst = sc.worst_currents or sc.reed_stuck
    I = {k: x.get("peggiore", x["v"]) if worst else x["v"] for k, x in d["correnti_ma"].items()}
    T = {k: x["v"] for k, x in d["durate_s"].items()}
    r = d["radio"]
    i_sw = switch_drive_ma(d["interruttore_3v3sw"])
    i_sens = I["as5600_attivo"] + I["ina3221_attivo"] + I["sonda_terreno_attiva"] + i_sw
    i_wait = I["esp_cpu_attiva"] if sc.cpu_active_during_radio else I["esp_light_sleep"]

    toa_tx = toa_s(sc.payload_bytes, r)
    toa_ack = toa_s(len(d["ack_esempio"]), r)
    t_rx_ok = T["ack_ritardo_base"] + toa_ack
    t_rx = T["finestra_ack"] if sc.ack_full_windows else t_rx_ok
    n_rx = sc.n_tx  # one ACK window after every transmission

    ph = {}
    ph["boot"] = I["esp_cpu_attiva"] * T["boot"]
    ph["accensione sensori + stabilizzazione"] = (I["esp_light_sleep"] + i_sens) * T["stabilizzazione_3v3sw"]
    ph["letture (BME280, INA3221, AS5600, sonda)"] = (
        I["esp_cpu_attiva"] + i_sens + I["pullup_i2c_medio"]) * T["letture"]         + I["bme280_misura"] * T["misura_bme280"]
    i_wind = I["esp_light_sleep"] + (0.0 if sc.sensors_off_during_wind else i_sens)
    ph["campionamento vento %.0f s" % T["vento"]] = i_wind * T["vento"]
    wakes = (2 * sc.wind_hz + d["risvegli_vento_hz"]["letture_direzione_hz"]["v"]) * T["vento"]
    ph["risvegli CPU nel vento (%d)" % round(wakes)] = I["esp_cpu_attiva"] * T["risveglio_light_sleep"] * wakes
    vcc = d["interruttore_3v3sw"]["v_alim"]["v"]
    if sc.reed_stuck or sc.anemo_stuck:  # D-020: internal pull-up, on only during the window
        r_anemo = d["ingressi_impulsi"]["anemo_pullup_ohm"]["v"] + d["ingressi_impulsi"]["anemo_serie_ohm"]["v"]
        ph["pull-up ANEMO con reed chiuso"] = vcc / r_anemo * 1000 * T["vento"]
    ph["chiusura (I2C, 3V3_SW off)"] = I["esp_cpu_attiva"] * T["chiusura"]
    ph["init radio"] = (I["esp_cpu_attiva"] + I["sx1276_standby"]) * T["init_radio"]
    ph["TX (%d x %.0f ms)" % (sc.n_tx, toa_tx * 1000)] = sc.n_tx * (i_wait + I["sx1276_tx"]) * toa_tx
    ph["finestra ACK (%d x %.0f ms)" % (n_rx, t_rx * 1000)] = n_rx * (i_wait + I["sx1276_rx"]) * t_rx
    polls = math.ceil((sc.n_tx * toa_tx + n_rx * t_rx) / T["controllo_irq"])
    ph["TX/ACK: letture registro IRQ (%d)" % polls] = polls * I["esp_cpu_attiva"] * T["risveglio_light_sleep"]
    if sc.n_tx > 1:
        ph["pausa prima del ritentativo"] = (sc.n_tx - 1) * (i_wait + I["sx1276_standby"]) * T["pausa_ritentativo"]
    if sc.radio_skipped:
        for name in [n for n in ph if n.startswith(("init radio", "TX", "finestra ACK"))]:
            ph[name] = 0.0
    cycle_mas = sum(ph.values())

    i_rest_ma = sum(I[k] for k in REST_ITEMS)
    i_stuck_ma = 0.0
    if sc.reed_stuck:
        i_stuck_ma = vcc / d["ingressi_impulsi"]["rain_pullup_ohm"]["v"] * 1000
    i_rest_tot_ma = i_rest_ma + i_stuck_ma

    interval = params["stazione"]["intervallo_s"]
    cycles_day = 86400.0 / interval
    rain_mas = sc.rain_pulses_day * I["esp_cpu_attiva"] * T["risveglio_pioggia"]
    cycles_mah = cycle_mas * cycles_day / 3600.0
    rain_mah = rain_mas / 3600.0
    rest_mah = i_rest_tot_ma * 24.0           # conservative: not deducted for active time
    self_mah = params["batteria"]["capacita_mah"] * sc.self_discharge_pct_month / 100.0 / DAYS_PER_MONTH
    # A hang keeps the CPU active, and at worst sensors or receiver on, until the watchdog fires.
    fault_mas = (I["esp_cpu_attiva"] + max(i_sens, I["sx1276_rx"])) * (
        T["scadenza_ciclo"] + T["watchdog_dopo_scadenza"])
    fault_mah = sc.fault_resets_day * fault_mas / 3600.0
    total_mah = cycles_mah + rain_mah + rest_mah + self_mah + fault_mah
    cap = params["batteria"]["capacita_mah"] * d["limiti_spec01"]["capacita_utile_frazione"]["v"]
    days = cap / total_mah
    airtime_h = (3600.0 / interval) * sc.n_tx * toa_tx
    return {
        "sc": sc, "phases": ph, "cycle_mas": cycle_mas, "rest_ua": i_rest_tot_ma * 1000,
        "rest_mah": rest_mah, "cycles_mah": cycles_mah, "rain_mah": rain_mah, "self_mah": self_mah,
        "total_mah": total_mah, "days": days, "months": days / DAYS_PER_MONTH,
        "toa_tx": toa_tx, "toa_ack": toa_ack, "duty": airtime_h / 3600.0,
        "i_sens_ma": i_sens, "i_sw_ma": i_sw, "cycles_day": cycles_day, "cap": cap,
    }


def print_result(res: dict) -> None:
    sc = res["sc"]
    print("\n=== %s ===" % sc.name)
    print("  payload %d B, TX %d, ToA TX %.1f ms, ToA ACK %.1f ms, duty %.3f %%"
          % (sc.payload_bytes, sc.n_tx, res["toa_tx"] * 1000, res["toa_ack"] * 1000, res["duty"] * 100))
    for name, q in res["phases"].items():
        print("  %-44s %8.2f mAs  (%4.1f %%)" % (name, q, 100 * q / res["cycle_mas"]))
    print("  %-44s %8.2f mAs" % ("TOTALE CICLO", res["cycle_mas"]))
    print("  riposo (batteria)               %8.1f uA" % res["rest_ua"])
    print("  mAh/giorno: cicli %.3f + pioggia %.3f (%d imp.) + riposo %.3f + autoscarica %.3f = %.3f"
          % (res["cycles_mah"], res["rain_mah"], sc.rain_pulses_day, res["rest_mah"], res["self_mah"],
             res["total_mah"]))
    print("  autonomia: %.0f giorni = %.1f mesi (capacita' utile %.0f mAh)"
          % (res["days"], res["months"], res["cap"]))


def limit_checks(nom: dict, d: dict) -> list[tuple[str, float, float, bool]]:
    """Limits applied to the nominal case: (label, computed value, limit, passed)."""
    lim = {k: x["v"] for k, x in d["limiti_spec01"].items()}
    upper = [
        ("riposo <= %.0f uA" % lim["riposo_ua_max"], nom["rest_ua"], lim["riposo_ua_max"]),
        ("ciclo <= %.0f mAs" % lim["ciclo_mas_max"], nom["cycle_mas"], lim["ciclo_mas_max"]),
        ("totale <= %.1f mAh/g" % lim["totale_mah_giorno_max"], nom["total_mah"], lim["totale_mah_giorno_max"]),
        ("duty cycle <= %.0f %%" % (lim["duty_cycle_max"] * 100), nom["duty"], lim["duty_cycle_max"]),
    ]
    checks = [(label, value, limit, value <= limit) for label, value, limit in upper]
    months = lim["autonomia_mesi_min"]
    checks.append(("autonomia >= %.0f mesi (SYS-04)" % months, nom["months"], months, nom["months"] >= months))
    return checks


def nominal_scenario(d: dict, name: str = "NOMINALE", ack_full_windows: bool = False, **changes) -> Scenario:
    """The case the limits apply to, optionally with some assumptions changed."""
    return Scenario(name, len(d["payload_esempio"]), 1, ack_full_windows, False,
                    d["pioggia_impulsi_giorno"]["nominale"]["v"], d["risvegli_vento_hz"]["nominale"]["v"], **changes)


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    d, params = load()
    pay_max = d["radio"]["payload_max_byte"]["v"]
    cell = d["autoscarica"]["cella_pct_mese"]["v"]
    pack = cell + d["autoscarica"]["protezione_pct_mese"]["v"]

    scenarios = [
        ("nominale", nominal_scenario(d)),
        ("peggiore", Scenario("PEGGIORE (retry sempre, ACK mai ricevuto, %d B, reed bloccati chiusi)" % pay_max,
                              pay_max, 2, True, True, d["pioggia_impulsi_giorno"]["peggiore"]["v"],
                              d["risvegli_vento_hz"]["peggiore"]["v"])),
        ("compon. peggiori", nominal_scenario(d, "NOMINALE con le correnti massime dei componenti a 25 C",
                                              worst_currents=True)),
        ("autosc. cella", nominal_scenario(d, "NOMINALE + autoscarica cella %.0f %%/mese" % cell,
                                           self_discharge_pct_month=cell)),
        ("anemo chiuso", nominal_scenario(d, "NOMINALE + anemometro fermo con reed chiuso", anemo_stuck=True)),
        ("cella + anemo", nominal_scenario(d, "NOMINALE + autoscarica cella + reed anemometro chiuso",
                                           self_discharge_pct_month=cell, anemo_stuck=True)),
        ("cella+protez.", nominal_scenario(d, "NOMINALE + autoscarica cella e protezione %.0f %%/mese" % pack,
                                           self_discharge_pct_month=pack)),
        ("base spenta", nominal_scenario(d, "NOMINALE con base spenta a lungo (una trasmissione, finestra ACK intera)",
                                         ack_full_windows=True)),
        ("base sp.+cella", nominal_scenario(d, "NOMINALE con base spenta + autoscarica cella", ack_full_windows=True,
                                            self_discharge_pct_month=cell)),
        ("fase guasta", nominal_scenario(d, "Radio che si blocca, saltata e ritentata una volta al giorno",
                                         radio_skipped=True, fault_resets_day=d["guasti"]["reset_al_giorno"]["v"])),
        ("bus I2C bloc.", nominal_scenario(d, "Bus I2C che blocca la CPU: tre fasi saltate e ritentate",
                                           fault_resets_day=d["guasti"]["reset_al_giorno_i2c"]["v"])),
        ("fase g. sens.", nominal_scenario(d, "Sensore che si blocca, saltato e ritentato una volta al giorno",
                                           fault_resets_day=d["guasti"]["reset_al_giorno"]["v"])),
        ("v. vento", nominal_scenario(d, "VARIANTE informativa: 3V3_SW spento durante i 3 s di vento",
                                      sensors_off_during_wind=True)),
        ("v. CPU", nominal_scenario(d, "VARIANTE informativa: CPU attiva (polling) durante TX/RX",
                                    cpu_active_during_radio=True)),
    ]

    print("Budget energetico SYS-04  (intervallo %d s = %.0f cicli/giorno, batteria %d mAh)"
          % (params["stazione"]["intervallo_s"], 86400 / params["stazione"]["intervallo_s"],
             params["batteria"]["capacita_mah"]))
    results = [compute(s, d, params) for _, s in scenarios]
    print("Corrente interruttore 3V3_SW acceso: %.2f mA; sensori accesi: %.2f mA"
          % (results[0]["i_sw_ma"], results[0]["i_sens_ma"]))
    for res in results[:2]:
        print_result(res)

    nom = results[0]
    print("\n--- Sintesi ---")
    print("%-16s %10s %12s %10s %8s %8s" % ("caso", "riposo uA", "mAs/ciclo", "mAh/g", "mesi", "duty %"))
    for (label, _), res in zip(scenarios, results):
        print("%-16s %10.1f %12.1f %10.3f %8.1f %8.3f" % (
            label, res["rest_ua"], res["cycle_mas"], res["total_mah"], res["months"], res["duty"] * 100))

    print("\n--- Verifica limiti spec 01 (caso nominale) ---")
    ok = True
    for label, value, _, good in limit_checks(nom, d):
        ok &= good
        print("  [%s] %s (calcolato %.4g)" % ("OK" if good else "FAIL", label, value))
    by_type: dict[str, list[str]] = {}
    for k, x in d["correnti_ma"].items():
        by_type.setdefault(x["tipo"], []).append(k)
    print("\nNota: correnti da datasheet: %d, stime: %d (%s). Nessun valore e' misurato."
          % (len(by_type.get("datasheet", [])), len(by_type.get("stima", [])),
             ", ".join(by_type.get("stima", []))))
    print("RISULTATO: %s" % ("OK" if ok else "FALLITO (caso nominale fuori dai limiti SYS-04)"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
