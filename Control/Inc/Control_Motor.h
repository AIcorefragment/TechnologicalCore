#ifndef CONTROL_MOTOR_H
#define CONTROL_MOTOR_H

#include "Control_Pose.h"

void Motor_Off(void);
void Motor_DriveTo(const AIM_POSE *pose);

#endif
