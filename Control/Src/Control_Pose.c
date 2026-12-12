#include "Control_Pose.h"
#include "Control_IK.h"
#include "stdint.h"
#include "stdlib.h"

static float Clamp_Value(float v,float min,float max){
    if (v<min)return min;
    if (v>max)return max;
    return v;
}

static float Rand_Range(float min,float max){
    return min+(max-min)*((float)rand()/(float)RAND_MAX);
}

AIM_POSE Pose_Default(void){
    AIM_POSE p;
    p.x = -100.0f;
    p.y = 200.0f;
    p.z = 500.0f;
    p.theta = 0.0f;
    p.phi = 90.0f;
    p.alpha = 0.0f;
    return p;
}

AIM_POSE Pose_Clamp(AIM_POSE p,uint8_t level){
    p.x = Clamp_Value(p.x,POSE_X_MIN,POSE_X_MAX);
    p.y = Clamp_Value(p.y,POSE_Y_MIN,POSE_Y_MAX);
    p.z = Clamp_Value(p.z, POSE_Z_MIN, POSE_Z_MAX);
    if(level<=1){
        p.theta = 0.0f;
        p.phi = 90.0f;
        p.alpha = 0.0f;
    }
    else{
        p.theta = Clamp_Value(p.theta, POSE_TH_MIN,POSE_TH_MAX);
        p.phi = Clamp_Value(p.phi, POSE_PH_MIN, POSE_PH_MAX);
        p.alpha = Clamp_Value(p.alpha, POSE_AL_MIN,POSE_AL_MAX);
    }
    return p;
}

AIM_POSE Pose_Random(uint8_t level){
    AIM_POSE p;

    p.x = Rand_Range(POSE_X_MIN, POSE_X_MAX);
    p.y = Rand_Range(POSE_Y_MIN, POSE_Y_MAX);
    p.z = Rand_Range(POSE_Z_MIN, POSE_Z_MAX);

    if (level <= 1)
    {
        p.theta = 0.0f;
        p.phi   = 90.0f;
        p.alpha = 0.0f;
    }
    else
    {
        p.theta = Rand_Range(POSE_TH_MIN, POSE_TH_MAX);
        p.phi   = Rand_Range(POSE_PH_MIN, POSE_PH_MAX);
        
        float zmin,zmax;
        IK_ZWindow(p.phi, &zmin,&zmax);
        if (zmin < POSE_Z_MIN)zmin = POSE_Z_MIN;
        if (zmax > POSE_Z_MAX)zmax = POSE_Z_MAX;    
        if (zmin >= zmax)zmin = zmax = (zmin + zmax) * 0.5f;
        p.z = Rand_Range(zmin, zmax);

        p.alpha = Rand_Range(POSE_AL_MIN, POSE_AL_MAX);
    }

    return Pose_Clamp(p, level);
}

void Pose_Set(AIM_POSE *p, POSE_AXIS axis, float value){
    if (p==NULL)return;
    switch (axis){
        case POSE_AXIS_X:     p->x     = value; break;
        case POSE_AXIS_Y:     p->y     = value; break;
        case POSE_AXIS_Z:     p->z     = value; break;
        case POSE_AXIS_THETA: p->theta = value; break;
        case POSE_AXIS_PHI:   p->phi   = value; break;
        case POSE_AXIS_ALPHA: p->alpha = value; break;
        default: break;    
    }
}

float Pose_Get(const AIM_POSE *p, POSE_AXIS axis){
    if (p == NULL)return 0.0f;
    switch(axis){
        case POSE_AXIS_X:     return p->x;
        case POSE_AXIS_Y:     return p->y;
        case POSE_AXIS_Z:     return p->z;
        case POSE_AXIS_THETA: return p->theta;
        case POSE_AXIS_PHI:   return p->phi;
        case POSE_AXIS_ALPHA: return p->alpha;
        default:              return 0.0f;
    }
}