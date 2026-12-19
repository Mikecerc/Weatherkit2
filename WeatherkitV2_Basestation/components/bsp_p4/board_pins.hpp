#pragma once
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "sdkconfig.h"
namespace wk::pins {
// ESP32-P4-Pico 40-pin header silkscreen GPIO numbers, viewed USB-C up.
// These are proposed external wiring assignments. The display keeps GPIO7/8 on
// I2C1.
constexpr auto LORA_SPI_HOST = SPI2_HOST;
#if CONFIG_WK_USE_M10N_UART
// LoRa connections verified on the base-station PCB with the M10N jumpers.
constexpr auto LORA_PIN_MOSI = GPIO_NUM_15, LORA_PIN_MISO = GPIO_NUM_16,
               LORA_PIN_SCLK = GPIO_NUM_14, LORA_PIN_CS = GPIO_NUM_5;
constexpr auto LORA_PIN_RST = GPIO_NUM_6, LORA_PIN_BUSY = GPIO_NUM_3,
               LORA_PIN_DIO1 = GPIO_NUM_4, LORA_PIN_RXSW = GPIO_NUM_17;
#else
constexpr auto LORA_PIN_MOSI = GPIO_NUM_17, LORA_PIN_MISO = GPIO_NUM_16,
               LORA_PIN_SCLK = GPIO_NUM_18, LORA_PIN_CS = GPIO_NUM_19;
constexpr auto LORA_PIN_RST = GPIO_NUM_14, LORA_PIN_BUSY = GPIO_NUM_15,
               LORA_PIN_DIO1 = GPIO_NUM_6, LORA_PIN_RXSW = GPIO_NUM_NC;
#endif
// Match the SPI clock validated by the raw-LoRa receiver on this wiring.
constexpr int LORA_SPI_CLOCK_HZ = 1000000;
// SX1262 SetDIO3AsTcxoCtrl voltage code 2 = 1.8 V. Match the installed module.
constexpr uint8_t LORA_TCXO_VOLTAGE = 2;
constexpr uint32_t LORA_TCXO_DELAY_TICKS = 512; // 8 ms at 15.625 us per tick.
constexpr auto GPS_I2C_PORT = I2C_NUM_0;
constexpr auto GPS_PIN_SDA = GPIO_NUM_4, GPS_PIN_SCL = GPIO_NUM_5,
               GPS_PIN_1PPS = GPIO_NUM_3;
constexpr unsigned GPS_I2C_ADDR = 0x42, GPS_I2C_FREQ_HZ = 400000;
// Temporary MAX-M10N jumper wires. These numbers are ESP32 GPIO labels.
constexpr auto M10N_PIN_RX = GPIO_NUM_18, M10N_PIN_TX = GPIO_NUM_19,
               M10N_PIN_1PPS = GPIO_NUM_54;
} // namespace wk::pins
