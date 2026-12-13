#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* ERROR MASK*/
#define MOTOR_ERR_UNDER_VOLTAGE (1u<<0)   // 欠压
#define MOTOR_ERR_OVER_VOLTAGE (1u<<1)    // 过压
#define MOTOR_ERR_OVER_CURRENT (1u<<2)    // 过流
#define MOTOR_ERR_DRIVER_OVER_TEMP (1u<<3)    // 驱动器过温
#define MOTOR_ERR_MOTOR_OVER_TEMP (1u<<4)     // 电机过温
#define MOTOR_ERR_COMM_LOST (1u<<5)   // 通信丢失
#define MOTOR_ERR_OVERLOAD_STALL (1u<<6)  // 堵转
#define MOTOR_ERR_SENSOR_CALIB_FAULT (1u<<7)  // 编码器异常

#define MNUM 3

#define MOTOR_COMM_TIMEOUT_MS 500

#define MOTOR_SOFTSTOP_IQ 300   /* 单位 1/16.5A */
#define MOTOR_SETTLE_SPEED 10  /* |speed| < 1dps 视为归位 */
#define MOTOR_SETTLE_TIME_MS 1000   /* 低速需连续保持的毫秒数 */
#define MOTOR_SOFTSTOP_TIMEOUT 15000    /* 软停止总超时 */
#define MOTOR_SOFTSTOP_RESEND_MS 200    /* 0xA2 重发节流 */

#define MOTOR_LIMIT_MIN -179.0f
#define MOTOR_LIMIT_MAX 179.0f

#define MOTOR_ANGLE_RESEND_MS 200
#define MOTOR_ARRIVE_TOL 0.5f
#define MOTOR_ARRIVE_CNT 5

#define MOTOR_MOVE_SPEED 25

typedef enum{
    MOTOR_NONE,
    MOTOR_LK_MG8016,
    MOTOR_TYPE_COUNTER
}motor_type;

typedef enum{
    FORWARD = 1,
    REVERSE = 0
}MotorDirection_t;

typedef enum{
    OPEN=1,
    CLOSE=0
}MotorState_t;

typedef enum {
    ONLINE = 1,
    OFFLINE = 0
}MotorOnline_t;

typedef struct{
    uint32_t FrameCounter;
    uint32_t LastTick;
    int16_t RealSpeed;
    int16_t Current;
    int16_t Voltage;
    int16_t Temperature;
}Motor_Feedback_Data;

typedef struct{
    uint8_t SoftStopping;
    uint8_t SoftStopFail;
    uint16_t SettleCnt;
    uint16_t ResendCnt;
    uint16_t SoftStopCnt;
    uint8_t StopReason;
}Motor_SoftStop_t;

typedef struct{
    motor_type type;
    uint8_t id;
    uint8_t CAN_ID;
    float Reductionratio;
    MotorDirection_t Dir;

    MotorOnline_t Online;
    MotorState_t State;
    uint8_t Enabled;

    Motor_Feedback_Data FeedbackData;

    float RealAngle;
    float TargetAngle;
    uint32_t ZeroRef;
    uint32_t EncoderRaw;
    int16_t Realcirnum;
    uint8_t First_Frame;

    float SoftMinAngle;
    float SoftMaxAngle;

    uint32_t LastSentRaw;
    uint16_t AngleResendCnt;
    uint8_t Arrived;
    uint8_t ArriveCnt;
    uint32_t ArriveFrame;

    Motor_SoftStop_t SoftStop;

    uint8_t ErrorMask;
    uint8_t FaultSent;

    int16_t Out;
}motor_t;

extern motor_t Arm_Motor[MNUM];

float Motor_GetAngle(motor_t *mot);

void Motor_Init(void);
void MotortypeRegister(motor_t *mot,MotorDirection_t dir,motor_type type,uint8_t Reductionratio,uint32_t Motor_id,uint8_t Can_id);
void Motor_SetLimit(motor_t *mot,float min_angle,float max_angle);  /* 关节软限位 */

uint8_t Motor_IsError(motor_t *mot);
uint8_t Motor_IsArrived(motor_t*mot);   /* 到位判定 */

void Motor_Poll(void);  /* 总调度 */
void Motor_Watchdog(motor_t*mot);   /* 掉线检测 */
void Motor_SoftStopPoll(motor_t *mot);  /* 缓降推进 */
void Motor_AnglePoll(motor_t *mot); /* 目标改变提示及兜底重发 */

void Motor_SetTargetAngle(motor_t*mot,float angle); /* 写意图与定限位 */
void Motor_GoHome(motor_t *mot);
void Motor_SoftStop(motor_t *mot);  /* 发起缓降 */
void Motor_FaultPoll(motor_t* mot);

#endif
