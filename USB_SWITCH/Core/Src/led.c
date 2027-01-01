#include "led.h"

void turn_led_on(LedState_t state) {
    if(state == TURN_TOGGLE){
        // Toggle PC13; ODR13 is 1 = LED off and 0 = LED on for this active-low LED.
        GPIOC->ODR ^= GPIO_ODR_ODR13;
    } else if(state == TURN_ON) {
        // Drive PC13 low to turn the active-low onboard LED on.
        GPIOC->ODR &= ~(GPIO_ODR_ODR13);
    } else {
        // Drive PC13 high to turn the active-low onboard LED off.
        GPIOC->ODR |= GPIO_ODR_ODR13;
    }
}
