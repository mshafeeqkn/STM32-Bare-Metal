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
        GPIOC->ODR ^= GPIO_ODR_ODR13;
    } else if(state == TURN_ON) {
        GPIOC->ODR &= ~(GPIO_ODR_ODR13);
    } else {
        GPIOC->ODR |= GPIO_ODR_ODR13;
    }
}

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    // Update SystemCoreClock after SystemInit() based on the active RCC clock source.
    SystemCoreClockUpdate();

    // Enable clock for GPIOC and GPIOB peripherals
    RCC->APB2ENR |= (RCC_APB2ENR_IOPCEN | RCC_APB2ENR_IOPBEN);

    // Configure PC13 pin as output push-pull maximum speed 10MHz
    GPIOC->CRH &= ~(GPIO_CRH_CNF13 | GPIO_CRH_MODE13);
    GPIOC->CRH |= GPIO_CRH_MODE13_0;

    // Configure PB0 pin as input pull up or pull down
    GPIOB->CRL &= ~(GPIO_CRL_CNF0 | GPIO_CRL_MODE0);
    GPIOB->CRL |= GPIO_CRL_CNF0_1;

    // PBO as pull up
    GPIOB->ODR |= GPIO_ODR_ODR0;

    // By default the ouptu will be high, turn it off
    TURN_OFF_LED();

    while (1) {
        TURN_ON_LED();
        delay(20);
        TURN_OFF_LED();
        delay(200);
        TURN_ON_LED();
        delay(20);
        TURN_OFF_LED();
        delay(1500);
    }
}
