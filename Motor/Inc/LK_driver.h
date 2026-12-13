#ifndef LK_DRIVER_H
#define LK_DRIVER_H

#include<stdint.h>
#include"Motor.h"

#define LK_STDID 0X140

void LK_MotorEnable(uint8_t Motor_ID,uint8_t CAN_ID);
void LK_MotorDisable(motor_t* mot);
void LK_MotorStop(motor_t*mot); /* 正常停机 */

void LK_SingleAngleControl_Raw(motor_t *mot, uint32_t angle_control);   /* 目标角度下发 */
void LK_SpeedControl(motor_t*mot,int32_t speed_control,int16_t iq_limit);   /* 软停止缓降 */
void LK_iqControl(int16_t iq_control, uint8_t Motor_ID,uint8_t CAN_ID);     /* 调力矩 */

void LK_ReadMotorState1(motor_t* mot);
void LK_ReadMotorState2(motor_t* mot);
void LK_ReadSingleAngle(motor_t *mot);

void LK_MotorState1_ParaHandle(motor_t*mot, uint8_t *d);
void LK_SingleAngle_ParaHandle(motor_t *mot, uint8_t *d);
void LK_Motor_ParaHandle(motor_t *mot, uint8_t *d);

void LK_SingleAngleControl_Spd(motor_t *mot,uint8_t dir,uint16_t max_speed, uint32_t angle_control);

uint32_t LK_AngleToRaw(motor_t*mot,float angle);    /* 角度换算编码器 */
uint8_t LK_ErrorState_To_MotorErrorMask(uint8_t lk_errorState);

void LK_Received_infoHandle(uint8_t CANx,uint32_t stdid, uint8_t aData[]);  /* 接收分发 */

#endif
