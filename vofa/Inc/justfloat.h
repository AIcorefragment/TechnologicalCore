#ifndef CODE_JUSTFLOAT_H_
#define CODE_JUSTFLOAT_H_

#include "stdint.h"
#include "stm32h7xx_hal.h"

#define CH_COUNT 20  // 最大浮点通道数

/* 模块状态 */
typedef enum{
    JUSTFLOAT_OK = 0,
    JUSTFLOAT_BUSY,
    JUSTFLOAT_ERROR,
    JUSTFLOAT_INVALID_PARAM
}JustFloat_Status_t;

void JustFloat_Init(UART_HandleTypeDef *huart);

JustFloat_Status_t JustFloat_Send(
    const float *data,
    uint16_t channel_count
);

/* 状态查询 */
uint8_t JustFloat_IsBusy(void);

/* 回调函数 */
void JustFloat_TxCpltCallback(UART_HandleTypeDef *huart);

void JustFloat_ErrorCallback(UART_HandleTypeDef *huart);

#endif