#ifndef BSP_UART_LOCAL_H
#define BSP_UART_LOCAL_H

#include "usart.h"
#include <stdint.h>

void BSP_UART_Init(void);
void BSP_UART_Send(const char *text);
uint8_t BSP_UART_SendAsync(const char *text, uint16_t len);

#endif
