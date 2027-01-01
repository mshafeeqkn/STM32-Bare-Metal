/* USER CODE BEGIN Header */
/**
  ****************************************************************************
  * @file           : uart.h
  * @brief          : Header for uart.c file.
  *                   This file contains the UART driver function declarations.
  ****************************************************************************
  */
/* USER CODE END Header */

#ifndef __UART_H
#define __UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx.h"
#include <stddef.h>

#define UART_TX_ENABLE  0x01U
#define UART_RX_ENABLE  0x02U

void uart1_setup(uint8_t uart_mode);
void uart1_send_char(char ch);
void uart1_send_string(const char *format, ...);
void uart1_send_hex32(uint32_t value);
void uart1_send_hex32_prefixed(const char *label, uint32_t value);
void uart1_get_string(char *buff, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H */
