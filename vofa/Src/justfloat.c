#include "justfloat.h"
#include "string.h"

#define JUSTFLOAT_TAIL_SIZE 4
#define JUSTFLOAT_FRAME_SIZE (CH_COUNT * sizeof(float) + JUSTFLOAT_TAIL_SIZE)

static UART_HandleTypeDef *justfloat_huart = NULL;

static uint8_t justfloat_tx_buffer[JUSTFLOAT_FRAME_SIZE];

static volatile uint8_t justfloat_tx_busy = 0;

static const uint8_t justfloat_tail[JUSTFLOAT_TAIL_SIZE] = {0x00,0x00,0x80,0x7F};


void JustFloat_Init(UART_HandleTypeDef *huart)
{
    justfloat_huart = huart;
    justfloat_tx_busy = 0;
}

JustFloat_Status_t JustFloat_Send(const float *data,uint16_t channel_count)
{
    if (justfloat_huart == NULL || data == NULL || channel_count == 0 || channel_count > CH_COUNT) {
        return JUSTFLOAT_INVALID_PARAM;
    }

    if (justfloat_tx_busy) {
        return JUSTFLOAT_BUSY;
    }

    justfloat_tx_busy = 1;

    uint16_t data_size = channel_count * sizeof(float);

    memcpy(justfloat_tx_buffer, data, data_size);
    memcpy(&justfloat_tx_buffer[data_size], justfloat_tail, JUSTFLOAT_TAIL_SIZE);

    /* 按实际通道数发，长度 = 数据 + 帧尾；不要用 CH_COUNT 算固定长度，
       否则 channel_count 小于 CH_COUNT 时帧尾会落在帧中间。 */
    uint16_t frame_size = data_size + JUSTFLOAT_TAIL_SIZE;

    HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(justfloat_huart, justfloat_tx_buffer, frame_size);

    if (result != HAL_OK) {
        justfloat_tx_busy = 0;
        return JUSTFLOAT_ERROR;
    }

    return JUSTFLOAT_OK;
}

uint8_t JustFloat_IsBusy(void)
{
    return justfloat_tx_busy;
}

void JustFloat_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == justfloat_huart) {
        justfloat_tx_busy = 0;
    }
}

void JustFloat_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == justfloat_huart) {
        justfloat_tx_busy = 0;
    }
}
