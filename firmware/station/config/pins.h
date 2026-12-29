#pragma once
/**
 * @file pins.h
 * @brief Station pinout, ESP32-C6-DevKitC-1. Source of truth: docs/spec/01-elettronica.md.
 *
 * Do not use: 5, 8 (RGB LED), 9, 15 (strapping), 12, 13 (USB), 16, 17 (UART).
 * GPIO 11 is free (expansion header).
 */

namespace pins {

constexpr int SOIL_ADC = 0;    ///< Soil probe, ADC1.
constexpr int RAIN = 1;        ///< Rain reed, LP GPIO, EXT1 wake, active low.
constexpr int BTN_RESET = 2;   ///< Config reset button, LP GPIO, EXT1 wake, active low.
constexpr int ANEMO = 3;       ///< Anemometer reed, LP GPIO, active low, pulse counting.
/// Panel voltage, ADC1_CH4. Strapping pin MTMS (SDIO sampling edge only): never pull it nor drive it.
constexpr int VPAN_ADC = 4;
constexpr int I2C_SDA = 6;     ///< I2C data (BME280, AS5600, INA3221).
constexpr int I2C_SCL = 7;     ///< I2C clock.
constexpr int SENS_EN = 10;    ///< High = switched sensor rail (3V3_SW) on.
constexpr int LORA_NSS = 18;   ///< SX1276 chip select.
constexpr int LORA_MOSI = 19;  ///< SX1276 SPI MOSI.
constexpr int LORA_MISO = 20;  ///< SX1276 SPI MISO.
constexpr int LORA_SCK = 21;   ///< SX1276 SPI clock.
constexpr int LORA_RST = 22;   ///< SX1276 reset.
constexpr int LORA_DIO0 = 23;  ///< SX1276 DIO0 (TxDone/RxDone).

/**
 * Panel voltage / voltage on VPAN_ADC. PROVISIONAL, da_confermare: 1 Mohm + 100 kohm is only an
 * assumption (28.6 V -> 2.6 V), the final divider comes from the PCB. This is the only place to change.
 */
constexpr float VPAN_DIVIDER = 11.0f;

}  // namespace pins
