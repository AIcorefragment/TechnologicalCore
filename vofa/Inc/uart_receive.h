#ifndef UART_RECEIVER_H_
#define UART_RECEIVER_H_

#include "stm32h7xx_hal.h"
#include "stdint.h"
#include "main.h"
#include "FreeRTOS.h"
#include "stddef.h"

void UART_Receiver_Init(UART_HandleTypeDef *huart);

void UART_Receiver_Start(void);

/* 空闲中断 + DMA 的回调：一次收到 Size 个字节（帧结束或缓冲区满） */
void UART_Receiver_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

/* 串口错误（溢出/帧错误等）后重新挂接收 */
void UART_Receiver_ErrorCallback(UART_HandleTypeDef *huart);

size_t UART_Receiver_Read(uint8_t *buffer, size_t length, TickType_t wait_ticks);

#endif
