#include"Control_IK.h"
#include"math.h"
#include<stdio.h>

Joint_t joint[JOINT_NUM];

void Joint_Init(void){
    joint[0].alpha = PI/2;
    joint[1].alpha = -PI/2;
    joint[2].alpha = PI/2;
    
    joint[0].a = joint[1].a = joint[2].a = 0;

    joint[0].d = 83.5;
    joint[1].d = -53.65;
    joint[2].d = 79.5;

    joint[0].theta = joint[1].theta = joint[2].theta = 0.0f;
    joint[0].sth = joint[1].sth = joint[2].sth = 0.0f;
    joint[0].cth = joint[1].cth = joint[2].cth = 1.0f;
}

float Angle_Trans(float angle){
    return angle<=PI/2 ? angle : angle-PI;
}

uint8_t Inverse_K(const AIM_POSE *pose){
    if (pose == NULL)return 0;

    /* 指定ALPHA Z PHI的解算 */
    float alpha = pose->alpha*DEG2RAD;
    float z = pose->z;
    float phi = pose->phi*DEG2RAD;

    float CAl = cos(alpha);
    float SAl = sin(alpha);
    float CPhi = cos(phi);
    float SPhi = sin(phi);
    float z3 = z + E_Y_J3*SPhi*SAl + E_Z_J3*CPhi;

    joint[0].cth = (z3 - CPhi*joint[2].d - Zb)/joint[1].d;
    if (fabs(joint[0].cth)>1)return 0;
    joint[0].theta = Angle_Trans(acos(joint[0].cth));
    joint[0].sth = sin(joint[0].theta);

    if (fabs(joint[0].sth) < 1e-6f)return 0;
    joint[1].sth = CPhi/joint[0].sth;
    if (fabs(joint[1].sth)>1)return 0;
    joint[1].theta =  asin(joint[1].sth);
    joint[1].cth = cos(joint[1].theta);

    float A = joint[0].cth;
    float B = joint[0].sth*joint[1].cth;
    float C = -SPhi*CAl;
    float D = SPhi*SAl;

    joint[2].sth = (A*C-B*D)/(A*A+B*B);
    if (fabs(joint[2].sth)>1)return 0;
    joint[2].cth = (A*D+B*C)/(A*A+B*B);
    joint[2].theta = atan2(joint[2].sth, joint[2].cth);
    
    return 1;
}

void Forward_K(AIM_POSE *pose){
    if (pose==NULL)return;

    float c1 = joint[0].cth, c2 = joint[1].cth, c3 = joint[2].cth;
    float s1 = joint[0].sth, s2 = joint[1].sth, s3 = joint[2].sth;
    float d1 = joint[0].d, d2 = joint[1].d, d3 = joint[2].d;

    pose->x = (c1*s2*d3 - s1*d2 + Xb) - (-c1*c2*s3-s1*c3)*E_Y_J3 - c1*s2*E_Z_J3;
    pose->y = (-c2*d3 - d1 + Yb) + s2*s3*E_Y_J3 + c2*E_Z_J3;
    pose->z = (s1*s2*d3+c1*d2+Zb) - (-s1*c2*s3+c1*c3)*E_Y_J3 - s1*s2*E_Z_J3;
    pose->phi = Angle_Trans(acos(s1*s2));
    pose->alpha = atan2(-s1*c2*s3+c1*c3, -(s1*c2*c3+c1*s3));
    pose->theta = atan2(-s2*c3/sin(pose->phi), (s1*c2*c3+c1*s3)/sin(pose->phi));
}