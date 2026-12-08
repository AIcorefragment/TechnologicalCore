#include "uart_receive.h"
#include "stream_buffer.h"

/*
 * USART10 接收：空闲中断 + DMA
 *
 * 旧做法是 HAL_UART_Receive_IT 每次收 1 字节，921600 下每秒约 9 万次中断，
 * CPU 被吃掉一大截，而且每次都要重新挂接收。
 * 现在改成 DMA 一次收一块，只在“总线空闲”或“缓冲区满”时进一次中断。
 */

#define UART_RX_STREAM_SIZE 256
#define UART_RX_DMA_CHUNK   64

static uint8_t rx_dma_buf[UART_RX_DMA_CHUNK];

static UART_HandleTypeDef *rx_uart = NULL;
static StreamBufferHandle_t rx_stream = NULL;

/* 重新挂起 DMA 接收，并关掉半传输中断（数据量小，HT 中断纯属打扰） */
static void uart_receiver_arm(void)
{
    if (rx_uart == NULL)
    {
        return;
    }

    (void)HAL_UARTEx_ReceiveToIdle_DMA(rx_uart, rx_dma_buf, sizeof(rx_dma_buf));

    if (rx_uart->hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(rx_uart->hdmarx, DMA_IT_HT);
    }
}

void UART_Receiver_Init(UART_HandleTypeDef *huart)
{
    rx_uart = huart;
    rx_stream = xStreamBufferCreate(UART_RX_STREAM_SIZE, 1);
}

void UART_Receiver_Start(void)
{
    if (rx_uart == NULL || rx_stream == NULL)
    {
        return;
    }

    uart_receiver_arm();
}

/* 由 HAL_UARTEx_RxEventCallback 调用（见 main.c） */
void UART_Receiver_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (huart != rx_uart || rx_stream == NULL || Size == 0)
    {
        return;
    }

    xStreamBufferSendFromISR(rx_stream, rx_dma_buf, Size, &xHigherPriorityTaskWoken);

    uart_receiver_arm();

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

size_t UART_Receiver_Read(uint8_t *buffer, size_t length, TickType_t wait_ticks)
{
    if (rx_stream == NULL || buffer == NULL || length == 0)
    {
        return 0;
    }

    return xStreamBufferReceive(rx_stream, buffer, length, wait_ticks);
}

void UART_Receiver_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != rx_uart)
    {
        return;
    }

    /* 溢出/噪声等错误后，DMA 可能已经停了，重新挂一次；
       若当前接收还在进行，HAL 会返回 BUSY，这里忽略即可。 */
    uart_receiver_arm();
}
