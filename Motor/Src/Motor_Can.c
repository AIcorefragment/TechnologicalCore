#include "Motor_Can.h"
#include "fdcan.h"

QueueHandle_t Queue_CANSend;
CanSend_Type CAN_Tx_Msg;
CanReceived_Handle CanReceived_infoHandle;   /* 函数指针定义：extern 声明对应的实体 */

void Motor_Can_init(void){
    FDCAN_FilterTypeDef sFilterConfig;

    Queue_CANSend = xQueueCreate(30,sizeof(CanSend_Type));
    
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterID1 = 0x00;
    sFilterConfig.FilterID2 = 0x00;

    HAL_FDCAN_ConfigFilter(&hfdcan1,&sFilterConfig);
    HAL_FDCAN_ConfigFilter(&hfdcan2,&sFilterConfig);
    HAL_FDCAN_ConfigFilter(&hfdcan3,&sFilterConfig);

    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_Start(&hfdcan2);
    HAL_FDCAN_Start(&hfdcan3);

    HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);
    HAL_FDCAN_ActivateNotification(&hfdcan2,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);
    HAL_FDCAN_ActivateNotification(&hfdcan3,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);

}

void CANTransmit(FDCAN_HandleTypeDef *hfdcan,uint32_t std_id,uint8_t aData[]){
    FDCAN_TxHeaderTypeDef TxHeader;

    TxHeader.Identifier = std_id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0x00;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,&TxHeader,aData)!=HAL_OK){
        uint32_t retry = 0;
        while (retry < 1000 && HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, aData)!=HAL_OK){
            retry++;
        }
    }
}

void Task_CAN(void*parameters){
    while(1){
        xQueueReceive(Queue_CANSend,&CAN_Tx_Msg,portMAX_DELAY);

        switch(CAN_Tx_Msg.CANx){
            case CANSEND_1: CANTransmit(&hfdcan1, CAN_Tx_Msg.stdID, CAN_Tx_Msg.Data);break;
            case CANSEND_2: CANTransmit(&hfdcan2, CAN_Tx_Msg.stdID, CAN_Tx_Msg.Data);break;
            case CANSEND_3: CANTransmit(&hfdcan3,CAN_Tx_Msg.stdID,CAN_Tx_Msg.Data);break;
            default: break;
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,uint32_t RxFifo0ITs){
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t aData[8];
    uint8_t CANx = 0;

    (void)RxFifo0ITs;

    if (hfdcan == &hfdcan1)CANx = CANSEND_1;
    else if (hfdcan == &hfdcan2)CANx = CANSEND_2;
    else if (hfdcan == &hfdcan3)CANx = CANSEND_3;
    else return;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan,FDCAN_RX_FIFO0)>0){
        HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&RxHeader,aData);
        if (CanReceived_infoHandle != NULL){
            CanReceived_infoHandle(CANx, RxHeader.Identifier,aData);
        }
    }
}