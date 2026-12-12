#include "Control_Motor.h"
#include "Motor.h"
#include "LK_driver.h"
#include "Control_IK.h"
#include <stdio.h>
#include <math.h>

static const float Joint_Zero[3] = {0.0f, 0.0f, 0.0f};
static float last_sent_deg[MNUM] = {0.0f, 0.0f, 0.0f};
static uint8_t drive_inited = 0;

void Motor_Off(void){
    for (int i=0;i<MNUM;i++)Motor_SoftStop(&Arm_Motor[i]);
}

void Motor_DriveTo(const AIM_POSE *pose){
    if (pose == NULL)return;
    if (!Inverse_K(pose))return;

    for (int i=0;i<JOINT_NUM;i++){
        float deg = joint[i].theta*RAD2DEG;
        if(drive_inited && fabs(deg - last_sent_deg[i])<1.0f)continue;
        last_sent_deg[i] = deg;

        Joint_SetAngle(i, joint[i].theta*RAD2DEG);
    }
    drive_inited = 1;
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

    if (target < MOTOR_LIMIT_MIN)target = MOTOR_LIMIT_MIN;
    if (target > MOTOR_LIMIT_MAX)target = MOTOR_LIMIT_MAX;

    Motor_SetTargetAngle(mot,target);   
}

void Pose_UpdateReal(AIM_POSE *pose){
    if (pose == NULL)return;
    for (int i=0;i<JOINT_NUM;i++){
        float side = Arm_Motor[i].RealAngle;
        if (Arm_Motor[i].Dir == REVERSE)side = -side;
        float deg = side - Joint_Zero[i];
        joint[i].theta = deg*DEG2RAD;
        joint[i].sth = sin(joint[i].theta);
        joint[i].cth = cos(joint[i].theta);
    }
    Forward_K(pose);
}
