#include"Control_IK.h"
#include"Motor.h"
#include<math.h>
#include<stdio.h>

Joint_t joint[JOINT_NUM];

static float last_theta[JOINT_NUM] = {0.0f,0.0f,0.0f};
static uint8_t IK_inited = 0;

static float Wrap_PI(float a){
    while (a > PI)a-=2*PI;
    while (a < -PI)a+=2*PI;
    return a;
}

static uint8_t IK_BadAngle(float rad){
    if (isnan(rad) || isinf(rad))return 1;
    float deg = rad*RAD2DEG;
    if (deg < MOTOR_LIMIT_MIN || deg > MOTOR_LIMIT_MAX)return 1;
    return 0;
}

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
    /* 正负解问题 */
    float th_p = acos(joint[0].cth);
    float th_n = -th_p;
    if (!IK_inited){
        joint[0].theta = th_p;
        IK_inited = 1;
    }
    else {
        float dp = fabs(Wrap_PI(th_p - last_theta[0]));
        float dn = fabs(Wrap_PI(th_n-last_theta[0]));
        joint[0].theta = dp<=dn?th_p:th_n;
    }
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

    if (fabs(SPhi)<1e-3f)return 0;
    joint[2].sth = (A*C-B*D)/(A*A+B*B);
    if (fabs(joint[2].sth)>1)return 0;
    joint[2].cth = (A*D+B*C)/(A*A+B*B);
    joint[2].theta = atan2(joint[2].sth, joint[2].cth);
    
    if (IK_BadAngle(joint[0].theta))return 0;
    if (IK_BadAngle(joint[1].theta))return 0;
    if (IK_BadAngle(joint[2].theta))return 0;

    last_theta[0] = joint[0].theta;
    last_theta[1] = joint[1].theta;
    last_theta[2] = joint[2].theta;

    return 1;
}

float Angle_Trans(float angle){
    return angle>=PI/2?angle-PI:angle;
}

void Forward_K(AIM_POSE *pose){
    if (pose==NULL)return;

    float c1 = joint[0].cth, c2 = joint[1].cth, c3 = joint[2].cth;
    float s1 = joint[0].sth, s2 = joint[1].sth, s3 = joint[2].sth;
    float d1 = joint[0].d, d2 = joint[1].d, d3 = joint[2].d;
    float X3 = Xb + d1 + d3 * c2;
    float Y3 = Yb - d2 * s1 + d3 * c1 * s2;
    float Z3 = s1 * s2 * d3 + c1 * d2 + Zb;

    float R12 = s2 * s3;
    float R13 = c2;
    float R22 = -(c1 * c2 * s3 + s1 * c3);
    float R23 = c1 * s2;
    float R31 = s1 * c2 * c3 + c1 * s3;
    float R32 = -s1 * c2 * s3 + c1 * c3;
    float R33 = s1 * s2;

    pose->x = X3 + R12 * (-E_Y_J3) - R13 * E_Z_J3;
    pose->y = Y3 + R22 * (-E_Y_J3) - R23 * E_Z_J3;
    pose->z = Z3 + R32 * (-E_Y_J3) - R33 * E_Z_J3;
    pose->phi = acos(R33)*RAD2DEG;
    pose->alpha = atan2(R32, -R31)*RAD2DEG;
    pose->theta = atan2(R23, R13)*RAD2DEG;
}

void IK_ZWindow(float phi_deg,float *z_min, float *z_max){
    if (z_min == NULL || z_max == NULL)return;

    float phi = phi_deg*DEG2RAD;
    float arm = fabs(E_Z_J3)+joint[2].d;
    float band = fabs(joint[1].d);
    float sa = sin(POSE_AL_MAX*DEG2RAD);
    float h = band + E_Y_J3 * sin(phi) * sa;
    float center = Zb + arm*cos(phi);
    *z_min = center - h;
    *z_max = center + h;
}

void IK_PhiWindow(float z, float *phi_min, float *phi_max){
    if (phi_min==NULL || phi_max == NULL)return;
    float arm = fabs(E_Z_J3)+joint[2].d;
    float band = fabs(joint[1].d);
    float sa = sin(POSE_AL_MAX*DEG2RAD);
    float lo = -1.0f,hi=-1.0f;
    float phi;

    for (phi = POSE_PH_MIN;phi<=POSE_PH_MAX;phi+=0.1f){
        float c = cos(phi*DEG2RAD);
        float s = sin(phi*DEG2RAD);
        float h = band+E_Y_J3*s*sa;
        if(fabs(z-Zb-arm*c)<=h){
            if (lo<0)lo = phi;
            hi = phi;
        }
    }
    *phi_min = lo;
    *phi_max = hi;
}