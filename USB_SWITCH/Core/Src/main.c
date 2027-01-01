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
#include "led.h"
#ifdef ENABLE_DEBUG
#include "uart.h"
static void debug_print_istr(uint16_t istr);
#endif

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

void setup_system_clock(void) {
    // Enable the 8 MHz external crystal oscillator; USB timing depends on this HSE source.
    RCC->CR |= RCC_CR_HSEON;
    // Wait until the external oscillator is stable before using it.
    while ((RCC->CR & RCC_CR_HSERDY) == 0U) {}

    // At 72 MHz, use two wait states for Flash to avoid read timing violations.
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_2;

    // First switch SYSCLK to HSI; changing PLL settings while PLL drives SYSCLK is unsafe.
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {}

    // Disable PLL before changing PLL source/multiplication and AHB/APB prescalers.
    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {}

    // Select HSE as PLL input, multiply by 9 to obtain 72 MHz SYSCLK,
    // divide APB1 to 36 MHz, and keep USBPRE clear for 72 MHz / 1.5 = 48 MHz.
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_SW | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 |
                               RCC_CFGR_PPRE2 | RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE |
                               RCC_CFGR_PLLMULL | RCC_CFGR_USBPRE)) |
                RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLSRC |
                RCC_CFGR_PLLMULL9;

    // Start the PLL and wait for it to lock at 72 MHz.
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

    // Switch SYSCLK from HSI to the locked PLL output.
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    // Refresh the CMSIS clock variable now that HCLK and SYSCLK are 72 MHz.
    SystemCoreClockUpdate();
}

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    setup_system_clock();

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

#ifdef ENABLE_DEBUG
    // Enable remapped UART1 debugging: TX=PB6, RX=PB7, 9600 baud.
    uart1_setup(UART_TX_ENABLE);
    uart1_send_string("USB HID debug UART ready");
#endif

    usb_hid_init();

    while (1) {
#ifdef ENABLE_DEBUG
        uint16_t istr;
        while (usb_hid_pop_istr(&istr)) {
            debug_print_istr(istr);
        }

        static uint32_t reported_overflow = 0U;
        uint32_t overflow = usb_hid_get_istr_overflow();
        if ((overflow != 0U) && (overflow != reported_overflow)) {
            reported_overflow = overflow;
            uart1_send_hex32_prefixed("ISTR overflow:", overflow);
        }
#endif

        // usb_hid_send_key_a();
        // delay(50);
        // usb_hid_send_key_release();
        // delay(950);
    }
}

#ifdef ENABLE_DEBUG
static void debug_print_istr(uint16_t istr)
{
    uart1_send_string(
        "ISTR 0x%04X: EP=%u DIR=%s%s%s%s%s%s%s%s%s",
        (unsigned)istr,
        (unsigned)(istr & USB_ISTR_EP_ID),
        ((istr & USB_ISTR_DIR) != 0U) ? "TX" : "RX",
        ((istr & USB_ISTR_ESOF) != 0U) ? " ESOF" : "",
        ((istr & USB_ISTR_SOF) != 0U) ? " SOF" : "",
        ((istr & USB_ISTR_RESET) != 0U) ? " RESET" : "",
        ((istr & USB_ISTR_SUSP) != 0U) ? " SUSP" : "",
        ((istr & USB_ISTR_WKUP) != 0U) ? " WKUP" : "",
        ((istr & USB_ISTR_ERR) != 0U) ? " ERR" : "",
        ((istr & USB_ISTR_PMAOVR) != 0U) ? " PMAOVR" : "",
        ((istr & USB_ISTR_CTR) != 0U) ? " CTR" : "");
}
#endif
