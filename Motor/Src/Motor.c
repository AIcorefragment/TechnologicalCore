#include "Motor.h"
#include "LK_driver.h"
#include "Motor_Can.h"

motor_t Arm_Motor[MNUM];

static void Motor_Settle(motor_t *mot);

void Motor_Init(void){
    MotortypeRegister(&Arm_Motor[0],FORWARD,MOTOR_LK_MG8016,6,1,CANSEND_1);
    MotortypeRegister(&Arm_Motor[1],FORWARD,MOTOR_LK_MG8016,6,2,CANSEND_1);
    MotortypeRegister(&Arm_Motor[2],FORWARD,MOTOR_LK_MG8016,6,3,CANSEND_1);
    
    // Arm_Motor[0].ZeroRef = 64777;
    // Arm_Motor[1].ZeroRef = 23911;
    // Arm_Motor[2].ZeroRef = 28480;
    /* 待测：encoderRaw */
    Arm_Motor[0].ZeroRef = 0;
    Arm_Motor[1].ZeroRef = 0;
    Arm_Motor[2].ZeroRef = 0;

    for (int i=0;i<MNUM;i++){
        Motor_SetLimit(&Arm_Motor[i],MOTOR_LIMIT_MIN,MOTOR_LIMIT_MAX);
    }

    CanReceived_infoHandle = LK_Received_infoHandle;
}

void MotortypeRegister(motor_t *mot, MotorDirection_t dir, motor_type type,
                       uint8_t Reductionratio, uint32_t Motor_id, uint8_t Can_id){
    if (mot == NULL)return;

    mot->id = (uint8_t)Motor_id;
    mot->CAN_ID = Can_id;
    mot->type = type;
    mot->Dir = dir;
    mot->Reductionratio = (float)Reductionratio;

    mot->Online = OFFLINE;
    mot->State = CLOSE;
    mot->Enabled = 0;

    mot->FeedbackData.FrameCounter = 0;
    mot->FeedbackData.LastTick = 0;
    mot->FeedbackData.RealSpeed = 0;
    mot->FeedbackData.Current = 0;
    mot->FeedbackData.Voltage  = 0;
    mot->FeedbackData.Temperature = 0;

    mot->RealAngle = 0.0f;
    mot->TargetAngle = 0.0f;
    mot->ZeroRef = 0;
    mot->Realcirnum = 0;
    mot->First_Frame = 0;

    mot->SoftMinAngle = 0.0f;
    mot->SoftMaxAngle = 0.0f;

    mot->LastSentRaw = 0xFFFFFFFFu;
    mot->AngleResendCnt = 0;
    mot->Arrived = 0;
    mot->ArriveCnt = 0;
    mot->ArriveFrame = 0;

    mot->SoftStop.SoftStopping = 0;
    mot->SoftStop.SoftStopFail = 0;
    mot->SoftStop.SettleCnt = 0;
    mot->SoftStop.ResendCnt = 0;
    mot->SoftStop.SoftStopCnt = 0;
    mot->SoftStop.StopReason = 0;

    mot->ErrorMask = 0;
    mot->Out = 0;
    mot->FaultSent = 0;
}

void Motor_SetLimit(motor_t *mot,float min_angle,float max_angle){
    if (mot == NULL)return;

    if (min_angle>max_angle){
        float t = min_angle;
        min_angle = max_angle;
        max_angle = t;
    }
    mot->SoftMinAngle = min_angle;
    mot->SoftMaxAngle = max_angle;
}

uint8_t Motor_IsError(motor_t *mot){
    if (mot==NULL)return 0;
    return (mot->ErrorMask!=0)?1:0;
}

uint8_t Motor_IsArrived(motor_t *mot){
    if (mot->Online!=ONLINE)return 0;
    if (mot->ArriveFrame == mot->FeedbackData.FrameCounter)return mot->Arrived;

    mot->ArriveFrame = mot->FeedbackData.FrameCounter;

    float err = mot->TargetAngle - Motor_GetAngle(mot);
    if (err < MOTOR_ARRIVE_TOL && err > -MOTOR_ARRIVE_TOL){
        if(++(mot->ArriveCnt) >= MOTOR_ARRIVE_CNT)mot->Arrived = 1;
    }
    else{
        mot->ArriveCnt = 0;
        mot->Arrived = 0;
    }
    return mot->Arrived;
}

void Motor_Poll(void){
    static uint8_t divider = 0;
    motor_t *mot;

    if (++divider>=10){
        divider = 0;
        for (int i=0;i<MNUM;i++){
            LK_ReadMotorState1(&Arm_Motor[i]);
            LK_ReadMotorState2(&Arm_Motor[i]);
            LK_ReadSingleAngle(&Arm_Motor[i]);
        }
    }

    for (int i=0;i<MNUM;i++){
        mot = &Arm_Motor[i];
        Motor_FaultPoll(mot);
        Motor_Watchdog(mot);
        Motor_SoftStopPoll(mot);
        if (Motor_IsError(mot) || mot->Online!=ONLINE)continue;
        Motor_AnglePoll(mot);
        Motor_IsArrived(mot);
    }
}

void Motor_Watchdog(motor_t *mot){
    if (mot->Online != ONLINE)return;

    if ((HAL_GetTick()-mot->FeedbackData.LastTick)>MOTOR_COMM_TIMEOUT_MS){
        mot->ErrorMask |= MOTOR_ERR_COMM_LOST;
        mot->Online = OFFLINE;
        mot->Enabled = 0;
        LK_MotorStop(mot);
    }
}

static void Motor_Settle(motor_t *mot){
    LK_MotorStop(mot);
    mot->SoftStop.SoftStopping = 0;
    mot->SoftStop.SettleCnt = 0;
    mot->SoftStop.StopReason = 0;
    mot->State = CLOSE;
    mot->Enabled = 0;
}

void Motor_SoftStopPoll(motor_t *mot){
    if(!mot->SoftStop.SoftStopping)return;

    if (++(mot->SoftStop.SoftStopCnt) > MOTOR_SOFTSTOP_TIMEOUT){
        mot->SoftStop.SoftStopping = 0;
        mot->SoftStop.SoftStopFail = 1;
        LK_MotorStop(mot);
        mot->State = CLOSE;
        mot->Enabled = 0;
        return;
    }
    if (mot->ErrorMask){
        mot->SoftStop.SoftStopping = 0;
        mot->SoftStop.SoftStopFail = 1;
        mot->SoftStop.StopReason = mot->ErrorMask;
        LK_MotorStop(mot);
        mot->State = CLOSE;
        mot->Enabled = 0;
        return;
    }
    if (++(mot->SoftStop.ResendCnt)>=MOTOR_SOFTSTOP_RESEND_MS){
        mot->SoftStop.ResendCnt = 0;
        LK_SpeedControl(mot,0,MOTOR_SOFTSTOP_IQ);
    }

    /* 归位判定 */
    int16_t spd = mot->FeedbackData.RealSpeed;
    if(spd < MOTOR_SETTLE_SPEED && spd > -MOTOR_SETTLE_SPEED){
        if(++(mot->SoftStop.SettleCnt) >= MOTOR_SETTLE_TIME_MS)Motor_Settle(mot);
    }
    else{
        mot->SoftStop.SettleCnt = 0;    /*超过阈值重新计时，防抖*/
    }
}

void Motor_AnglePoll(motor_t *mot){
    if (mot->Online != ONLINE)return;
    if (!mot->Enabled)return;
    if (mot->SoftStop.SoftStopping)return;

    uint32_t raw = LK_AngleToRaw(mot,mot->TargetAngle);

    if (raw == mot->LastSentRaw){
        if(++(mot->AngleResendCnt)<MOTOR_ANGLE_RESEND_MS)return;
    }

    float cur_out = mot->Realcirnum*360.0f + mot->RealAngle;
    int32_t cur_raw = (int32_t)(cur_out * mot->Reductionratio * 100.0f);
    int32_t span = (int32_t)(36000u * (uint32_t)mot->Reductionratio);
    int32_t diff = (int32_t)raw - cur_raw;

    while (diff >  (int32_t)(span / 2))diff -= (int32_t)span;
    while (diff <= -(int32_t)(span / 2))diff += (int32_t)span;

    uint8_t dir = (diff >= 0) ? 0x00 : 0x01;    // 0x00 顺时针  0x01逆时针

    mot->AngleResendCnt = 0;
    mot->LastSentRaw = raw;
    mot->Arrived = 0;
    mot->ArriveCnt = 0;
    LK_SingleAngleControl_Spd(mot,dir,MOTOR_MOVE_SPEED,raw);
}

void Motor_SetTargetAngle(motor_t *mot,float angle){
    if (mot == NULL)return;

    if (angle>mot->SoftMaxAngle)angle = mot->SoftMaxAngle;
    if (angle<mot->SoftMinAngle)angle = mot->SoftMinAngle;
    mot->TargetAngle = angle;
}

void Motor_GoHome(motor_t*mot){
    Motor_SetTargetAngle(mot,0.0f);
}

void Motor_SoftStop(motor_t*mot){
    if(mot->Online != ONLINE)return;

    mot->SoftStop.SoftStopping = 1;
    mot->SoftStop.SoftStopFail = 0;
    mot->SoftStop.SettleCnt = 0;
    mot->SoftStop.ResendCnt = 0;
    mot->SoftStop.SoftStopCnt = 0;
    mot->SoftStop.StopReason = 0;

    LK_SpeedControl(mot,0,MOTOR_SOFTSTOP_IQ);
}

void Motor_FaultPoll(motor_t* mot){
    if ((mot->ErrorMask & (uint8_t)~MOTOR_ERR_COMM_LOST)==0)return;
    if (mot->FaultSent)return;
    mot->FaultSent = 1;

    LK_MotorDisable(mot);
    mot->State = CLOSE;
    mot->Enabled = 0;
}