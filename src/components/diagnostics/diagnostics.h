#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

/**
 * @brief Fast check of the 4 active components (ESP32-S3, Display + Brightness, LoRa, Mic).
 *        Safe and non-blocking at boot.
 */
void diagnosticsRunActive4();

/**
 * @brief Full 12-component pin-by-pin connectivity check (includes SD, I2C, GPS, ADC).
 */
void diagnosticsRunAll();

/**
 * @brief Poll Serial Monitor for commands ('active', 'diag', 'send <msg>', 'bl <pct>', 'gpio', 'help').
 *        Non-blocking; safe to call every iteration of loop().
 */
void diagnosticsHandleSerial();

#endif // DIAGNOSTICS_H
