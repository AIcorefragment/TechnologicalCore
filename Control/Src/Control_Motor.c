#include "Control_Motor.h"
#include "Motor.h"
#include "LK_driver.h"
#include "Control_IK.h"
#include <stdio.h>

static const float Joint_Zero[3] = {0.0f, 0.0f, 0.0f};

void Motor_Off(void){
    for (int i=0;i<MNUM;i++)Motor_SoftStop(&Arm_Motor[i]);
}

void Motor_DriveTo(const AIM_POSE *pose){
    if (pose == NULL)return;
    if (!Inverse_K(pose))return;

    for (int i=0;i<JOINT_NUM;i++){
        Joint_SetAngle(i, joint[i].theta*RAD2DEG);
    }
}

void Motor_On(void){
    for(int i=0;i<MNUM;i++){
        LK_MotorEnable(Arm_Motor[i].id, Arm_Motor[i].CAN_ID);
        Arm_Motor[i].Enabled = 1;
    }
}

void Joint_SetAngle(uint8_t j, float angle){
    if (j >= MNUM)return;

    motor_t* mot = &Arm_Motor[j];
    float target = angle + Joint_Zero[j];

    if (mot->Dir == REVERSE)target = -target;

    Motor_SetTargetAngle(mot,target);
}
