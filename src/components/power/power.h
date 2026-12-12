#ifndef POWER_H
#define POWER_H

#include <stdint.h>

// Hold duration required to power ON and power OFF (milliseconds)
constexpr uint32_t POWER_HOLD_ON_MS  = 3000;
constexpr uint32_t POWER_HOLD_OFF_MS = 3000;
constexpr uint32_t POWER_DEBOUNCE_MS = 50;

/**
 * @brief Initialize soft-latch power control and enforce 3-second hold to power ON.
 *        Must be called at the very start of setup() before heavy peripherals init.
 *        If powered via USB (button not pressed at boot), latches power ON automatically
 *        for seamless flashing and Serial debugging.
 */
void powerInit();

/**
 * @brief Non-blocking button handler to be called every iteration of loop().
 *        - Short press (< 3s): toggles display sleep / wake.
 *        - Long press (>= 3s): mutes audio, sleeps display, releases latch -> power OFF.
 */
void powerUpdate();

/**
 * @brief Cleanly shuts down peripherals and releases the hardware power latch.
 */
void powerShutdown();

/**
 * @brief Returns true if the display is currently in sleep mode.
 */
bool powerIsDisplayAsleep();

#endif // POWER_H
