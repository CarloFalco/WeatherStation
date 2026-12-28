#pragma once
/**
 * @file pins_gateway.h
 * @brief Gateway pinout. Board: gateway.board in config/parametri.yaml (default
 *        esp32-c6-devkitc-1, da_confermare). Provisional: same wiring as the station LoRa module.
 *
 * On the ESP32-C6-DevKitC-1 do not use GPIO 4, 5, 8, 9, 15 (strapping), 12, 13 (USB) and
 * 16, 17 (UART). For another board change this file and `board` in platformio.ini.
 */

namespace gw_pins {

constexpr int LORA_NSS = 18;   ///< SX1276 chip select.
constexpr int LORA_MOSI = 19;  ///< SX1276 SPI MOSI.
constexpr int LORA_MISO = 20;  ///< SX1276 SPI MISO.
constexpr int LORA_SCK = 21;   ///< SX1276 SPI clock.
constexpr int LORA_RST = 22;   ///< SX1276 reset.
constexpr int LORA_DIO0 = 23;  ///< SX1276 DIO0 (TxDone/RxDone).

}  // namespace gw_pins
