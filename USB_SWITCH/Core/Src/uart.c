/* USER CODE BEGIN Header */
/**
  ****************************************************************************
  * @file           : uart.c
  * @brief          : UART1 driver definitions
  ****************************************************************************
  */
/* USER CODE END Header */

#include "uart.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

static void uart1_send_byte(uint8_t ch)
{
    // Wait until the transmit data register is empty.
    while ((USART1->SR & USART_SR_TXE) == 0U) {}
    USART1->DR = ch;
}

void uart1_send_string(const char *format, ...)
{
    va_list args;
    char buffer[128];
    size_t i;
    size_t len;

    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    len = strlen(buffer);
    for (i = 0U; i < len; i++) {
        uart1_send_byte((uint8_t)buffer[i]);
    }

    // Add a line ending for terminals and serial monitors.
    uart1_send_byte('\r');
    uart1_send_byte('\n');

    // Wait until the final character has left the transmit shift register.
    while ((USART1->SR & USART_SR_TC) == 0U) {}
}

void uart1_setup(uint8_t uart_mode)
{
    uint16_t uart1_cr1_flags = 0U;

    // Enable USART1, GPIOB, and alternate-function clocks.
    RCC->APB2ENR |= (RCC_APB2ENR_USART1EN | RCC_APB2ENR_IOPBEN |
                     RCC_APB2ENR_AFIOEN);

    // USART1 remap: TX = PB6, RX = PB7.
    AFIO->MAPR |= AFIO_MAPR_USART1_REMAP;

    // 9600 baud with USART1 clocked at 72 MHz (BRR 0x1D4C).
    USART1->BRR = 0x1D4CU;

    if (uart_mode != 0U) {
        uart1_cr1_flags |= USART_CR1_UE;

        if ((uart_mode & UART_TX_ENABLE) != 0U) {
            uart1_cr1_flags |= USART_CR1_TE;

            // PB6 remapped TX: alternate-function push-pull output, 10 MHz.
            GPIOB->CRL &= ~(GPIO_CRL_CNF6 | GPIO_CRL_MODE6);
            GPIOB->CRL |= (GPIO_CRL_MODE6_0 | GPIO_CRL_CNF6_1);
        }

        if ((uart_mode & UART_RX_ENABLE) != 0U) {
            uart1_cr1_flags |= USART_CR1_RE;

            // PB7 remapped RX: floating input by default.
            GPIOB->CRL &= ~(GPIO_CRL_CNF7 | GPIO_CRL_MODE7);
            GPIOB->CRL |= GPIO_CRL_CNF7_1;
        }
    }

    USART1->CR1 |= uart1_cr1_flags;
}

static uint8_t uart1_get_byte(void)
{
    // Wait until the receive data register contains a complete byte.
    while ((USART1->SR & USART_SR_RXNE) == 0U) {}

    uint8_t data = (uint8_t)USART1->DR;

    // RXNE is normally cleared by reading DR, but clear it explicitly too.
    USART1->SR &= ~USART_SR_RXNE;

    return data;
}

void uart1_get_string(char *buff, size_t len)
{
    size_t i = 0U;

    do {
        buff[i] = (char)uart1_get_byte();

        // Stop on Enter or when the caller's maximum length is reached.
        if (buff[i] == '\r') {
            buff[i] = '\0';
            break;
        }

        i++;
    } while (i < len);

    if (i >= len && len > 0U) {
        buff[len - 1U] = '\0';
    }
}

void uart1_send_hex32(uint32_t value)
{
    static const char hex_digits[] = "0123456789ABCDEF";
    char hex[11];

    hex[0] = '0';
    hex[1] = 'x';

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t shift = (uint8_t)(28U - (i * 4U));
        hex[2U + i] = hex_digits[(value >> shift) & 0x0FU];
    }

    hex[10] = '\0';
    uart1_send_string("%s", hex);
}

void uart1_send_hex32_prefixed(const char *label, uint32_t value)
{
    static const char hex_digits[] = "0123456789ABCDEF";
    char hex[11];

    hex[0] = '0';
    hex[1] = 'x';

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t shift = (uint8_t)(28U - (i * 4U));
        hex[2U + i] = hex_digits[(value >> shift) & 0x0FU];
    }

    hex[10] = '\0';
    uart1_send_string("%s %s", label, hex);
}
