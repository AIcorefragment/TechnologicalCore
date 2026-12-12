#ifndef CONTROL_POSE_H
#define CONTROL_POSE_H

#include "stdint.h"

typedef struct{
  	float x,y,z,theta,phi,alpha;
}AIM_POSE;

typedef enum{
    POSE_AXIS_X = 0,
    POSE_AXIS_Y,
    POSE_AXIS_Z,
    POSE_AXIS_THETA,
    POSE_AXIS_PHI,
    POSE_AXIS_ALPHA
}POSE_AXIS;

#define POSE_X_MIN (-100.0f)
#define POSE_X_MAX (   0.0f)
#define POSE_Y_MIN ( 100.0f)
#define POSE_Y_MAX ( 300.0f)
#define POSE_Z_MIN ( 500.0f)
#define POSE_Z_MAX ( 700.0f)
#define POSE_TH_MIN ( -90.0f)
#define POSE_TH_MAX (  90.0f)
#define POSE_PH_MIN (   1.0f)
#define POSE_PH_MAX (  90.0f)
#define POSE_AL_MIN ( -45.0f)
#define POSE_AL_MAX (  45.0f)

AIM_POSE Pose_Default(void);
AIM_POSE Pose_Clamp(AIM_POSE pose, uint8_t level);
AIM_POSE Pose_Random(uint8_t level);
void Pose_Set(AIM_POSE* p, POSE_AXIS axis, float value);
float Pose_Get(const AIM_POSE* p, POSE_AXIS axis);

#endif
