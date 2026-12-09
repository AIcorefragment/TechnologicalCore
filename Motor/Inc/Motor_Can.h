#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include<stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "fdcan.h"

#define CANSEND_1 1
#define CANSEND_2 2
#define CANSEND_3 3

typedef struct{
    uint8_t CANx;
    uint32_t stdID;
    uint8_t Data[8];
}CanSend_Type;

extern QueueHandle_t Queue_CANSend;

void Motor_Can_init(void);
void CANTransmit(FDCAN_HandleTypeDef *hfdcan,uint32_t std_id,uint8_t aData[]);
void Task_CAN(void *parameters);

typedef void (*CanReceived_Handle)(uint8_t CANx,uint32_t stdid,uint8_t aData[]);
extern CanReceived_Handle CanReceived_infoHandle;

#endif