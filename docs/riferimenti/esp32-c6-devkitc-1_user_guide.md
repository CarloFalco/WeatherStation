# ESP32-C6-DevKitC-1 - user guide (riassunto)

- URL: https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c6/esp32-c6-devkitc-1/user_guide.html
- Consultata: 2026-12-28. Non esiste un PDF della user guide: questo file è un riassunto con l'URL.
- Documenti hardware ufficiali (scaricati qui accanto):
  - Schema v1.4 (schede da PW-2024-03-0595 / PW-2024-03-0921): https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-schematics_v1.4.pdf  -> `esp32-c6-devkitc-1_schematic_v1.4.pdf`
  - Schema v1.3 (schede da PW-2023-07-0440): https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-schematics_v1.3.pdf (non scaricato)
  - Schema v1.2 (schede precedenti a PW-2023-07-0440): https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-schematics_v1.2.pdf  -> `esp32-c6-devkitc-1_schematic_v1.2.pdf`
  - PCB layout v1.2: https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-pcb-layout_v1.2.pdf
  - Dimensioni PDF v1.2: https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-dimensions_v1.2.pdf
  - Dimensioni DXF v1.2: https://dl.espressif.com/dl/schematics/esp32-c6-devkitc-1-dimensions_v1.2.dxf

## Header J1 (pin 1 -> 16, dall'alto, antenna in alto)
1 3V3 | 2 RST (CHIP_PU) | 3 GPIO4 | 4 GPIO5 | 5 GPIO6 | 6 GPIO7 | 7 GPIO0 | 8 GPIO1 | 9 GPIO8 (LED RGB) | 10 GPIO10 | 11 GPIO11 | 12 GPIO2 | 13 GPIO3 | 14 5V | 15 GND | 16 NC

## Header J3 (pin 1 -> 16)
1 GND | 2 TX (GPIO16, U0TXD) | 3 RX (GPIO17, U0RXD) | 4 GPIO15 (strapping) | 5 GPIO23 | 6 GPIO22 | 7 GPIO21 | 8 GPIO20 | 9 GPIO19 | 10 GPIO18 | 11 GPIO9 (strapping) | 12 GND | 13 GPIO13 (USB D+) | 14 GPIO12 (USB D-) | 15 GND | 16 NC

## Altro
- J5: ponticello 2-pin; togliendolo si interrompe l'alimentazione tra modulo e periferiche di bordo (per misurare la corrente del modulo con un amperometro). Con il ponticello montato (default) la scheda funziona normalmente. Se si alimenta dai pin 3V3 e GND, togliere J5.
- LED RGB indirizzabile su GPIO8.
- La pagina parla di un LDO 5 V -> 3,3 V e di un solo bridge USB-UART senza nominare i componenti (i nomi sono nello schema: SGM2212-3.3 e CP2102N, vedi README.md).
- Revisioni (note della pagina): v1.2 con v1.1 prima versione; PW-2023-02-0139+: J5 da dritto a curvo; PW-2023-07-0440+: R29 4,7k -> 10k, R6 10k -> 3,3k; PW-2024-03-0595 / 0921+: R7 su UART_RXD da 0 ohm a 470 ohm.
