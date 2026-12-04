// Minimal Arduino variant for the Heltec Mesh Node T114 (nRF52840 + SX1262).
// Pin numbers are derived from the Meshtastic firmware variant for this board
// (GPL-3.0 project, pin facts only). Arduino pin number == nRF GPIO number
// (P0.x = x, P1.x = 32 + x), see variant.cpp.
#ifndef _VARIANT_HELTEC_T114_
#define _VARIANT_HELTEC_T114_

#define VARIANT_MCK (64000000ul)
#define USE_LFXO // board has a 32.768 kHz crystal

#include "WVariant.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PINS_COUNT (48)
#define NUM_DIGITAL_PINS (48)
#define NUM_ANALOG_INPUTS (1)
#define NUM_ANALOG_OUTPUTS (0)

// LED (green, active low)
#define PIN_LED1 (32 + 3)
#define LED_BUILTIN PIN_LED1
#define LED_BLUE PIN_LED1  // the Bluefruit library expects these names
#define LED_GREEN PIN_LED1
#define LED_STATE_ON 0

// User button (active low)
#define PIN_BUTTON1 (32 + 10)

// Serial1 = GPS UART. The RX/TX pair is swapped at run time by the firmware
// (auto detect), these are only the defaults.
#define PIN_SERIAL1_RX (32 + 5)
#define PIN_SERIAL1_TX (32 + 7)

// Serial2 (not populated on the PCB)
#define PIN_SERIAL2_RX (0 + 9)
#define PIN_SERIAL2_TX (0 + 10)

// I2C
#define WIRE_INTERFACES_COUNT 2
#define PIN_WIRE_SDA (0 + 26)
#define PIN_WIRE_SCL (0 + 27)
#define PIN_WIRE1_SDA (0 + 16)
#define PIN_WIRE1_SCL (0 + 13)

// SPI 0: LoRa radio (SX1262) is on its own pins, header SPI below
#define SPI_INTERFACES_COUNT 2
#define PIN_SPI_MISO (0 + 23)
#define PIN_SPI_MOSI (0 + 22)
#define PIN_SPI_SCK (0 + 19)

// SPI 1: ST7789 TFT. The panel has no MISO line, but the Arduino SPI class
// wants a real GPIO there, so an unused one is named (P1.11).
#define PIN_SPI1_MISO (32 + 11)
#define PIN_SPI1_MOSI (32 + 9)
#define PIN_SPI1_SCK (32 + 8)

// Analog: battery divider on P0.04 (AIN2)
#define PIN_A0 (4)

#ifdef __cplusplus
}
#endif

#endif
