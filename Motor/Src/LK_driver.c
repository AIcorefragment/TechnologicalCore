#include"LK_driver.h"
#include"Motor_Can.h"
#include"FreeRTOS.h"

void LK_MotorEnable(uint8_t Motor_ID,uint8_t CAN_ID){
    CanSend_Type CANSend={0};

    CANSend.Data[0]=0x88;
    CANSend.stdID = LK_STDID+Motor_ID;
    CANSend.CANx = CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_MotorDisable(motor_t*mot){
    CanSend_Type CANSend = {0};

    CANSend.Data[0] = 0x80;
    CANSend.stdID = LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend, &CANSend, 0);
}

void LK_MotorStop(motor_t* mot){
    CanSend_Type CANSend = {0};

    CANSend.Data[0] = 0x81;
    CANSend.stdID = LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend, &CANSend, 0);
}

void LK_SingleAngleControl_Raw(motor_t *mot, uint32_t angle_control){
    CanSend_Type CANSend = {0};

    CANSend.Data[0]=0xA5;
    CANSend.Data[1]=0x00;
    CANSend.Data[4]=(uint8_t)(angle_control & 0xFF);
    CANSend.Data[5]=(uint8_t)((angle_control>>8) & 0xFF);
    CANSend.Data[6]=(uint8_t)((angle_control>>16) & 0xFF);
    CANSend.Data[7]=(uint8_t)((angle_control>>24) & 0xFF);
    CANSend.stdID = LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_SpeedControl(motor_t *mot,int32_t speed_control,int16_t iq_limit){
    CanSend_Type CANSend = {0};

    CANSend.Data[0] = 0xA2;
    CANSend.Data[2] = (uint8_t)(iq_limit & 0xFF);
    CANSend.Data[3] = (uint8_t)((iq_limit>>8) & 0xFF);
    CANSend.Data[4] = (uint8_t)(speed_control & 0xFF);
    CANSend.Data[5] = (uint8_t)((speed_control>>8) & 0xFF);
    CANSend.Data[6] = (uint8_t)((speed_control>>16) & 0xFF);
    CANSend.Data[7] = (uint8_t)((speed_control>>24) & 0xFF);

    CANSend.stdID = LK_STDID + mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_iqControl(int16_t iq_control, uint8_t Motor_ID,uint8_t CAN_ID){
    CanSend_Type CANSend={0};

    CANSend.Data[0]=0xA1;
    CANSend.Data[4]=(uint8_t)(iq_control & 0xFF);
    CANSend.Data[5]=(uint8_t)((iq_control>>8) & 0xFF);
    CANSend.stdID = LK_STDID+Motor_ID;
    CANSend.CANx = CAN_ID;

    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_ReadMotorState1(motor_t *mot){
    CanSend_Type CANSend = {0};
    CANSend.Data[0] = 0x9A;
    CANSend.stdID =LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_ReadSingleAngle(motor_t *mot){
    CanSend_Type CANSend={0};
    CANSend.Data[0]=0x94;
    CANSend.stdID = LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_ReadMotorState2(motor_t *mot){
    CanSend_Type CANSend={0};
    CANSend.Data[0]=0x9C;
    CANSend.stdID = LK_STDID+mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend,&CANSend,0);
}

void LK_SingleAngleControl_Spd(motor_t *mot, uint8_t dir, uint16_t max_speed, uint32_t angle_control){
    CanSend_Type CANSend = {0};
    CANSend.Data[0] = 0xA6;
    CANSend.Data[1] = dir;
    CANSend.Data[2] = (uint8_t)(max_speed & 0xFF);
    CANSend.Data[3] = (uint8_t)((max_speed >> 8) & 0xFF);
    CANSend.Data[4] = (uint8_t)(angle_control & 0xFF);
    CANSend.Data[5] = (uint8_t)((angle_control >> 8) & 0xFF);
    CANSend.Data[6] = (uint8_t)((angle_control >> 16) & 0xFF);
    CANSend.Data[7] = (uint8_t)((angle_control >> 24) & 0xFF);
    CANSend.stdID = LK_STDID + mot->id;
    CANSend.CANx = mot->CAN_ID;
    xQueueSend(Queue_CANSend, &CANSend, 0);
}


void LK_MotorState1_ParaHandle(motor_t *mot, uint8_t *d){
    mot->FeedbackData.Temperature = (int8_t)d[1];
    mot->FeedbackData.Voltage = (int16_t)(d[2]|(d[3]<<8));
    mot->FeedbackData.Current = (int16_t)(d[4]|(d[5]<<8));
    mot->State = (d[6]==0x00)?OPEN:CLOSE;
    mot->ErrorMask |= LK_ErrorState_To_MotorErrorMask(d[7]);
}

void LK_SingleAngle_ParaHandle(motor_t *mot, uint8_t *d){
    uint32_t circle = (uint32_t)d[4] | ((uint32_t)d[5]<<8) | ((uint32_t)d[6]<<16) | ((uint32_t)d[7]<<24);
    mot->EncoderRaw = circle;

    float single = (float)circle / 100.0f / mot->Reductionratio;
    while (single >= 360.0f)single -= 360.0f;
    while (single < 0.0f)single += 360.0f;

    if (mot->First_Frame == 0){
        mot->RealAngle = single;
        mot->Realcirnum = 0;
        mot->First_Frame = 1;
    }
    else {
        float delta = single - mot->RealAngle;
        if (delta <= -180.0f)mot->Realcirnum += 1;
        else if(delta > 180.0f)mot->Realcirnum -= 1;
        mot->RealAngle = single;
    }
}

void LK_Motor_ParaHandle(motor_t * mot,uint8_t *d){
    mot->FeedbackData.Temperature = (int8_t)d[1];
    mot->FeedbackData.Current = (int16_t)(d[2]|(d[3]<<8));
    mot->FeedbackData.RealSpeed = (int16_t)(d[4]|(d[5]<<8));
}

uint32_t LK_AngleToRaw(motor_t*mot,float angle){
    /* angle: targetAngle(°) -> 0xA6 angleControl(0.01°) */
    float zero_out = (float)mot->ZeroRef / (100.0f * mot->Reductionratio);
    float abs_out = angle + zero_out;    /* relative to the zero point of the encoder */
    int32_t total = (int32_t)(abs_out * mot->Reductionratio * 100.0f);
    int32_t range = (int32_t)(36000u * (uint32_t)mot->Reductionratio);
    total %= range;
    if (total < 0)total += range;
    return (uint32_t)total;


}

uint8_t LK_ErrorState_To_MotorErrorMask(uint8_t lk_errorState){
    uint8_t err_mask = 0;

    if (lk_errorState & (1u<<0))err_mask |= MOTOR_ERR_UNDER_VOLTAGE;
    if (lk_errorState & (1u<<1))err_mask |= MOTOR_ERR_OVER_VOLTAGE;
    if (lk_errorState & (1u<<2))err_mask |= MOTOR_ERR_DRIVER_OVER_TEMP;
    if (lk_errorState & (1u<<3))err_mask |= MOTOR_ERR_MOTOR_OVER_TEMP;
    if (lk_errorState & (1u<<4))err_mask |= MOTOR_ERR_OVER_CURRENT;
    if (lk_errorState & (1u<<5))err_mask |= MOTOR_ERR_OVER_CURRENT;
    if (lk_errorState & (1u<<6))err_mask |= MOTOR_ERR_OVERLOAD_STALL;
    if (lk_errorState & (1u<<7))err_mask |= MOTOR_ERR_COMM_LOST;

    return err_mask;
}

void LK_Received_infoHandle(uint8_t CANx,uint32_t stdid, uint8_t aData[]){
    uint8_t Motor_ID = stdid-LK_STDID;
    if(Motor_ID<1 || Motor_ID>32)return;

    for (int i=0;i<MNUM;i++){
        motor_t *mot = &Arm_Motor[i];
        if (mot->id != Motor_ID || mot->CAN_ID != CANx)continue;
        if (mot->type != MOTOR_LK_MG8016)continue;

        mot->FeedbackData.FrameCounter++;
        mot->FeedbackData.LastTick = HAL_GetTick();
        mot->ErrorMask &= ~MOTOR_ERR_COMM_LOST;     // 清除掉线错误
        mot->Online = ONLINE;
        
        switch(aData[0]){
            case 0x9A:LK_MotorState1_ParaHandle(mot,aData);break;
            case 0x9C:LK_Motor_ParaHandle(mot, aData);break;
            case 0x94:LK_SingleAngle_ParaHandle(mot,aData);break;
            default: break;
        }
        
        return;
    }
}

float Motor_GetAngle(motor_t *mot){
    float zero_out = (float)mot->ZeroRef / 100.0f / mot->Reductionratio;
    return mot->Realcirnum*360.0f + mot->RealAngle - zero_out;
}