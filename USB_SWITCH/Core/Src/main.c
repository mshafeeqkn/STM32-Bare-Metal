/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_hid.h"

#define TURN_ON_LED()            turn_led_on(TURN_ON)
#define TURN_OFF_LED()           turn_led_on(TURN_OFF)
#define TOGGLE_LED()             turn_led_on(TURN_TOGGLE)


typedef enum {
    TURN_OFF,
    TURN_ON,
    TURN_TOGGLE
} LedState_t;

void delay(uint32_t ms) {
    // DWT counts core clock cycles, so keep SystemCoreClock up to date.
    // Enable the Cortex-M trace subsystem; the DWT cycle counter is part of this
    // subsystem and will not run until trace access has been enabled.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // Start the DWT cycle counter so delay() can measure elapsed core-clock
    // cycles using DWT->CYCCNT. Setting this bit preserves other DWT controls.
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    while (ms-- > 0U) {
        uint32_t start = DWT->CYCCNT;
        uint32_t cycles = SystemCoreClock / 1000U;

        // Unsigned subtraction also makes this work across counter wraparound.
        __asm volatile (
            "1: ldr r2, [%[counter]]  \n"
            "   subs r2, r2, %[start] \n"
            "   cmp r2, %[cycles]     \n"
            "   blo 1b                \n"
            :
            : [counter] "r" (&DWT->CYCCNT), [start] "r" (start), [cycles] "r" (cycles)
            : "r2", "cc", "memory"
        );
    }
}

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

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    // Enable the 8 MHz external crystal oscillator; USB timing depends on this HSE source.
    RCC->CR |= RCC_CR_HSEON;
    // Wait until the external oscillator is stable before using it.
    while ((RCC->CR & RCC_CR_HSERDY) == 0U) {}

    // At 72 MHz, use two wait states for Flash to avoid read timing violations.
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_2;

    // Select HSE as PLL input, multiply by 9 to obtain 72 MHz SYSCLK,
    // and divide APB1 to 36 MHz so USB gets a 48 MHz derived clock.
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 |
                               RCC_CFGR_PPRE2 | RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE |
                               RCC_CFGR_PLLMULL)) |
                RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLSRC |
                RCC_CFGR_PLLMULL9;

    // Start the PLL and wait for it to lock at 72 MHz.
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

    // Switch SYSCLK from HSI/HSE to the locked PLL output.
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    // Refresh the CMSIS clock variable now that HCLK and SYSCLK are 72 MHz.
    SystemCoreClockUpdate();

    // Enable GPIOC and GPIOB peripheral clocks in the APB2 domain.
    RCC->APB2ENR |= (RCC_APB2ENR_IOPCEN | RCC_APB2ENR_IOPBEN);

    // Configure PC13: clear CNF/MODE fields, then MODE13_0 for output at 10 MHz.
    GPIOC->CRH &= ~(GPIO_CRH_CNF13 | GPIO_CRH_MODE13);
    GPIOC->CRH |= GPIO_CRH_MODE13_0;

    // Configure PB0: clear CNF/MODE, then CNF0_1 for input with pull-up/pull-down.
    GPIOB->CRL &= ~(GPIO_CRL_CNF0 | GPIO_CRL_MODE0);
    GPIOB->CRL |= GPIO_CRL_CNF0_1;

    // Write PB0 high to select the pull-up input state.
    GPIOB->ODR |= GPIO_ODR_ODR0;
    // Keep the LED off initially on this active-low pin.
    TURN_OFF_LED();

    usb_hid_init();

    while (1) {
        usb_hid_send_key_a();
        delay(50);
        usb_hid_send_key_release();
        delay(950);

        TOGGLE_LED();
    }
}
