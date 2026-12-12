#ifndef PINS_H
#define PINS_H

#include <Arduino.h>
#include <stdint.h>

// ==============================================================================
// POCKET NODE — ESP32-S3 N16R8 MASTER HARDWARE ARCHITECTURE (pins.h)
// ==============================================================================
// Target Board: ESP32-S3-DevKitC-1-N16R8 (16 MB Octal Flash, 8 MB Octal PSRAM)
//
// CRITICAL HARDWARE RESTRICTIONS FOR ESP32-S3 N16R8:
// 1. GPIO 26 through GPIO 37 are strictly RESERVED for internal Octal PSRAM and Flash.
//    NEVER assign or wire external components to GPIO 26-37!
// 2. Hardware Strapping Pins (GPIO 0, 3, 45, 46) are carefully managed so the board
//    boots reliably into firmware execution mode.
// 3. Native USB pins (GPIO 19 [D-], GPIO 20 [D+]) are reserved for USB JTAG / CDC.
// ==============================================================================

// ------------------------------------------------------------------------------
// 1. TFT DISPLAY (ILI9341 SPI — 240x320) + BC547 BACKLIGHT
// ------------------------------------------------------------------------------
constexpr int PIN_TFT_SCK = 12;  // SPI Clock (Hardware SPI2 / FSPI)
constexpr int PIN_TFT_MOSI = 11; // SPI Master Out Slave In (Data to Display)
constexpr int PIN_TFT_MISO = 13; // SPI Master In Slave Out (Diagnostics/Read)
constexpr int PIN_TFT_CS = 10;   // TFT Chip Select (Active LOW)
constexpr int PIN_TFT_DC = 9;    // Data / Command (LOW = Command, HIGH = Data)
constexpr int PIN_TFT_RST = 8;   // Hardware Reset (Active LOW pulse)
constexpr int PIN_TFT_BL = 7;    // Backlight PWM Control via BC547 NPN Transistor

// Optional Touch Controller (XPT2046) on the display module:
// Shares SPI2 bus (SCK=12, MOSI=11, MISO=13)
// constexpr int PIN_TOUCH_CS  = ... (optional if touch is wired)
// constexpr int PIN_TOUCH_IRQ = ... (optional touch interrupt)

// Backlight PWM Settings (LEDC Timer)
constexpr int TFT_PWM_CH = 0;      // LEDC Channel 0
constexpr int TFT_PWM_FREQ = 5000; // 5 kHz (no audible hum or flicker)
constexpr int TFT_PWM_RES = 8;     // 8-bit resolution (0 to 255)

// ------------------------------------------------------------------------------
// 2. MICROSD CARD MODULE (SPI3 Bus)
// ------------------------------------------------------------------------------
constexpr int PIN_SD_SCK = 18;  // SD SPI Clock (Shared bus with LoRa)
constexpr int PIN_SD_MOSI = 17; // SD SPI MOSI  (Shared bus with LoRa)
constexpr int PIN_SD_MISO = 16; // SD SPI MISO  (Shared bus with LoRa)
constexpr int PIN_SD_CS = 6;    // SD Card Chip Select (Dedicated)

// ------------------------------------------------------------------------------
// 3. LORA MODULE (SX1278 / RA-02 SPI — 433 MHz) WITH FULL INTERRUPT SUPPORT
// ------------------------------------------------------------------------------
// Shares high-speed SPI3 bus with MicroSD card (separate CS pins)
constexpr int PIN_LORA_SCK = 18;  // LoRa SPI Clock (Shared with SD)
constexpr int PIN_LORA_MOSI = 17; // LoRa SPI MOSI  (Shared with SD)
constexpr int PIN_LORA_MISO = 16; // LoRa SPI MISO  (Shared with SD)
constexpr int PIN_LORA_CS = 15;    
// LoRa Chip Select (NSS, Dedicated)
constexpr int PIN_LORA_RST = 14;  // LoRa Hardware Reset
 
// LoRa Interrupt Suite (for RadioLib / LoRaWAN / CAD):
constexpr int PIN_LORA_DIO0 = 21; // DIO0: Packet RxDone / TxDone (Primary Interrupt)
constexpr int PIN_LORA_DIO1 = 3;  // DIO1: RxTimeout / CAD Detected (Channel Activity Detection)
// Note: GPIO 38 reassigned to PIN_POWER_BTN (DIO2/FHSS not required for LoRa walkie-talkie)

// ------------------------------------------------------------------------------
// 4. DIGITAL I2S AUDIO SUBSYSTEM (FULL-DUPLEX: SPEAKER DAC + MEMS MIC)
// ------------------------------------------------------------------------------
// On ESP32-S3, I2S hardware operates full-duplex sharing common bit clock (BCLK)
// and word select (LRC/WS), with separate data out (DAC) and data in (MIC).

// Common I2S Clocks:
constexpr int PIN_I2S_BCLK = 42; // I2S Bit Clock (Continuous clock for DAC & Mic)
constexpr int PIN_I2S_LRC = 41;  // I2S Word Select / WS (Left/Right clock for DAC & Mic)

// Audio Output — MAX98357A I2S 3W DAC Amplifier:
constexpr int PIN_I2S_DIN = 47; // I2S Serial Audio Data Out (connects to MAX98357A DIN)
constexpr int PIN_DAC_SD = 46;  // MAX98357A SD_MODE: LOW = Ultra-low power Shutdown & Mute (0.015uA), HIGH = ON
                                // (Defaults LOW at boot, completely preventing speaker pops!)

// Audio Input — I2S Digital MEMS Microphone (INMP441 / SPH0645):INMP441 Mic
// Connects to: SCK -> PIN_I2S_BCLK (42), WS -> PIN_I2S_LRC (41), SD -> PIN_MIC_SD (5)
constexpr int PIN_MIC_SD = 5; // I2S Serial Data In from Microphone (Voice Control)
// Note: Tie INMP441 L/R pin to GND on the board to select the Left audio channel.

// ------------------------------------------------------------------------------
// 5. I2C BUS (Shared: PCF8575 Keypad Expander + RDA5807M FM Radio)
// ------------------------------------------------------------------------------
constexpr int PIN_I2C_SDA = 1; // I2C Serial Data
constexpr int PIN_I2C_SCL = 2; // I2C Serial Clock

constexpr uint8_t I2C_ADDR_KEYPAD = 0x20; // PCF8575 default address (A0=A1=A2=GND)
constexpr uint8_t I2C_ADDR_RADIO = 0x10;  // RDA5807M FM Radio primary address

// ------------------------------------------------------------------------------
// 6. GPS MODULE (NEO-6M UART)
// ------------------------------------------------------------------------------
constexpr int PIN_GPS_RX = 39; // ESP32 Hardware UART RX (Connects to GPS TX)
constexpr int PIN_GPS_TX = 40; // ESP32 Hardware UART TX (Connects to GPS RX)
constexpr int GPS_BAUD_RATE = 9600;

// ------------------------------------------------------------------------------
// 7. BATTERY MONITOR (ANALOG ADC)
// ------------------------------------------------------------------------------
// Connected to a 100k / 100k voltage divider on battery positive terminal.
constexpr int PIN_BATTERY_ADC = 4; // ADC1 Channel 3 (usable alongside Wi-Fi/BT)

// ------------------------------------------------------------------------------
// 8. ONBOARD USER RGB LED (WS2812 / NeoPixel)
// ------------------------------------------------------------------------------
#ifdef PIN_RGB_LED
#undef PIN_RGB_LED
#endif
constexpr int PIN_RGB_LED = 48; // Built-in addressable RGB LED on DevKitC-1
constexpr int RGB_LED_COUNT = 1;

// ------------------------------------------------------------------------------
// 9. POWER SWITCH / SOFT-LATCH (BD140 / AOD403 + BC547) & PTT
// ------------------------------------------------------------------------------
constexpr int PIN_POWER_BTN = 38;   // Input (active LOW via D2 & 10k pull-up to 3.3V)
constexpr int PIN_POWER_LATCH = 45; // Output (HIGH = latch ON, LOW = cut power)
constexpr int PIN_PTT = 0;          // Push-To-Talk button (active LOW, internal pull-up)

// ==============================================================================
// HELPER INITIALIZATION FUNCTIONS FOR PERIPHERALS
// ==============================================================================

// Latch system power ON via BC547 -> AOD403
inline void powerLatchOn()
{
    pinMode(PIN_POWER_LATCH, OUTPUT);
    digitalWrite(PIN_POWER_LATCH, HIGH);
}

// Cut system power OFF via BC547 -> AOD403
inline void powerLatchOff()
{
    pinMode(PIN_POWER_LATCH, OUTPUT);
    digitalWrite(PIN_POWER_LATCH, LOW);
}

// Put the MAX98357A audio amplifier into low-power silent shutdown
inline void audioAmpMute()
{
    pinMode(PIN_DAC_SD, OUTPUT);
    digitalWrite(PIN_DAC_SD, LOW); // Mute & 0.015uA shutdown
}

// Power on the MAX98357A audio amplifier
inline void audioAmpUnmute()
{
    pinMode(PIN_DAC_SD, OUTPUT);
    digitalWrite(PIN_DAC_SD, HIGH); // Enable amplifier
}

#endif // PINS_H
