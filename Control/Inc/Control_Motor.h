#ifndef CONTROL_MOTOR_H
#define CONTROL_MOTOR_H

#include "Control_Pose.h"

void Motor_Off(void);
void Motor_DriveTo(const AIM_POSE *pose);
void Motor_On(void);
void Joint_SetAngle(uint8_t j, float angle);
void Pose_UpdateReal(AIM_POSE *pose);

#endif
