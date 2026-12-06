#include "bsp_uart.h"
#include <string.h>
#include <stdio.h>

#define BSP_UART_TX_CAPACITY 512u
static uint8_t tx_buffer[BSP_UART_TX_CAPACITY];
static volatile uint8_t tx_busy;

void BSP_UART_Init(void)
{
  setvbuf(stdout, NULL, _IONBF, 0);
  tx_busy = 0u;
  HAL_NVIC_SetPriority(USART1_IRQn, 6u, 0u);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void BSP_UART_Send(const char *text)
{
  if (text == NULL) return;
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)text,
                          (uint16_t)strlen(text), 100u);
}

uint8_t BSP_UART_SendAsync(const char *text, uint16_t len)
{
  if ((text == NULL) || (len == 0u) || (len > BSP_UART_TX_CAPACITY) ||
      (tx_busy != 0u)) return 0u;
  memcpy(tx_buffer, text, len);
  tx_busy = 1u;
  if (HAL_UART_Transmit_IT(&huart1, tx_buffer, len) != HAL_OK) {
    tx_busy = 0u;
    return 0u;
  }
  return 1u;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1) tx_busy = 0u;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1) tx_busy = 0u;
}
