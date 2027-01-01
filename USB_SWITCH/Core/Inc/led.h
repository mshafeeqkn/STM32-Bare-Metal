#ifndef LED_H
#define LED_H

#include "main.h"

// States supported by the onboard LED helper.
typedef enum {
    TURN_OFF,
    TURN_ON,
    TURN_TOGGLE
} LedState_t;

// Set or change the onboard LED state.
void turn_led_on(LedState_t state);

// Public convenience macros for use from any C source file.
#define TURN_ON_LED()       turn_led_on(TURN_ON)
#define TURN_OFF_LED()      turn_led_on(TURN_OFF)
#define TURN_TOGGLE_LED()   turn_led_on(TURN_TOGGLE)

// Backward-compatible alias.
#define TOGGLE_LED()        TURN_TOGGLE_LED()

#endif
