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

#define UART_TX_QUEUE_SIZE 256U

static volatile uint8_t uart_tx_queue[UART_TX_QUEUE_SIZE];
static volatile uint16_t uart_tx_head;
static volatile uint16_t uart_tx_tail;

static void uart1_queue_byte(uint8_t ch)
{
    uint16_t next = (uint16_t)((uart_tx_head + 1U) % UART_TX_QUEUE_SIZE);

    // Drop data if the ring buffer is full; never block the USB/other caller.
    if (next != uart_tx_tail) {
        uart_tx_queue[uart_tx_head] = ch;
        uart_tx_head = next;

        // TXE interrupt will drain the queue.
        USART1->CR1 |= USART_CR1_TXEIE;
    }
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
        uart1_queue_byte((uint8_t)buffer[i]);
    }

    // Add a line ending for terminals and serial monitors.
    uart1_queue_byte('\r');
    uart1_queue_byte('\n');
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

    if ((uart_mode & UART_TX_ENABLE) != 0U) {
        NVIC_SetPriority(USART1_IRQn, 3U);
        NVIC_EnableIRQ(USART1_IRQn);
    }
}

static uint8_t uart1_get_byte(void)
{
    // Wait until the receive data register contains a complete byte.
    while ((USART1->SR & USART_SR_RXNE) == 0U) {}

    uint8_t data = (uint8_t)USART1->DR;

    // Reading DR clears RXNE; clear it explicitly to preserve the original behavior.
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

    uart1_queue_byte('0');
    uart1_queue_byte('x');

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t shift = (uint8_t)(28U - (i * 4U));
        uart1_queue_byte((uint8_t)hex_digits[(value >> shift) & 0x0FU]);
    }

    uart1_queue_byte('\r');
    uart1_queue_byte('\n');
}

void uart1_send_hex32_prefixed(const char *label, uint32_t value)
{
    static const char hex_digits[] = "0123456789ABCDEF";

    for (const char *ch = label; *ch != '\0'; ch++) {
        uart1_queue_byte((uint8_t)*ch);
    }

    uart1_queue_byte(' ');
    uart1_queue_byte('0');
    uart1_queue_byte('x');

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t shift = (uint8_t)(28U - (i * 4U));
        uart1_queue_byte((uint8_t)hex_digits[(value >> shift) & 0x0FU]);
    }

    uart1_queue_byte('\r');
    uart1_queue_byte('\n');
}

void uart1_send_char(char ch)
{
    uart1_queue_byte((uint8_t)ch);
}

/* USART1 TXE interrupt handler */
void USART1_IRQHandler(void)
{
    if ((USART1->SR & USART_SR_TXE) != 0U) {
        if (uart_tx_head != uart_tx_tail) {
            USART1->DR = uart_tx_queue[uart_tx_tail];
            uart_tx_tail = (uint16_t)((uart_tx_tail + 1U) % UART_TX_QUEUE_SIZE);
        } else {
            // Queue drained: disable TXE interrupt until more bytes are queued.
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}
