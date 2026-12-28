# WeatherStation v4 — stazione meteo LoRa ESP32-C6

Stazione esterna a batteria (ESP32-C6-DevKitC-1 + SX1276 868 MHz) e ricevitore base LoRa → MQTT per Home Assistant,
con PCB KiCad a foro passante e parti stampate in 3D.

| Cartella | Contenuto |
|----------|-----------|
| `firmware/` | firmware stazione e ricevitore (PlatformIO, pioarduino) |
| `hardware/` | schema e PCB KiCad 10, export per JLCPCB |
| `cad/` | parti stampabili (build123d) |
| `config/parametri.yaml` | misure e modelli, modificabili dall'utente |
| `docs/spec/` | specifica (fonte di verità) |
| `docs/STATO.md` | stato di avanzamento |
| `tools/`, `scripts/` | budget energetico e controlli automatici |

Il progetto ESP32-S3 precedente è archiviato nel tag `archive/esp32-s3-v3.0.0-alpha.5` e nel branch `legacy/esp32-s3`.
