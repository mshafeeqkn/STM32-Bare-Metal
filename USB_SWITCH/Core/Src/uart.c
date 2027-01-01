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

static uint8_t uart1_queue_bytes(const uint8_t *data, size_t length)
{
    uint16_t head = uart_tx_head;
    uint16_t tail = uart_tx_tail;
    size_t free_bytes = (size_t)((tail + UART_TX_QUEUE_SIZE - head - 1U) % UART_TX_QUEUE_SIZE);

    if (length > free_bytes) {
        return 0U;
    }

    // Publish the new head only after all bytes are copied, so TXE ISR cannot
    // observe and transmit a partially enqueued line.
    uint16_t write_index = head;
    for (size_t i = 0U; i < length; i++) {
        uart_tx_queue[write_index] = data[i];
        write_index = (uint16_t)((write_index + 1U) % UART_TX_QUEUE_SIZE);
    }

    uart_tx_head = write_index;
    USART1->CR1 |= USART_CR1_TXEIE;
    return 1U;
}

static void uart1_queue_byte(uint8_t ch)
{
    (void)uart1_queue_bytes(&ch, 1U);
}

void uart1_send_string(const char *format, ...)
{
    va_list args;
    char buffer[128];

    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    size_t len = strlen(buffer);
    if (len > sizeof(buffer) - 3U) {
        len = sizeof(buffer) - 3U;
    }
    buffer[len++] = '\r';
    buffer[len++] = '\n';

    (void)uart1_queue_bytes((const uint8_t *)buffer, len);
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
    uart1_send_string("0x%08lX", (unsigned long)value);
}

void uart1_send_hex32_prefixed(const char *label, uint32_t value)
{
    uart1_send_string("%s 0x%08lX", label, (unsigned long)value);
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
