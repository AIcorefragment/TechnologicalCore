#ifndef CONTROL_IK_H
#define CONTROL_IK_H

#include"stdint.h"
#include"Control_Pose.h"

#define JOINT_NUM 3

#define PI 3.14159265f
#define RAD2DEG (180/PI)
#define DEG2RAD (PI/180)

#define E_Y_J3 47.42f
#define E_Z_J3 -225.42f
#define Xb -100.0f
#define Yb 300.0f
#define Zb 472.0f

typedef struct{
    float alpha;
    float a;
    float d;
    float theta;
    float sth;
    float cth;
}Joint_t;

extern Joint_t joint[JOINT_NUM];

void Joint_Init(void);
uint8_t Inverse_K(const AIM_POSE *pose);
void Forward_K(AIM_POSE *pose);
float Angle_Trans(float angle);
void IK_ZWindow(float phi_deg,float *z_min, float *z_max);
void IK_PhiWindow(float z, float *phi_min, float *phi_max);

#endif