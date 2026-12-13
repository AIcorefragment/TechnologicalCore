#ifndef CONTROL_STATE_H
#define CONTROL_STATE_H

#include "stdint.h"
#include "Control_Pose.h"

typedef enum{
    STATE_IDLE = 0,
    STATE_READY,
    STATE_RUNNING,
    STATE_STOPPED
} CONTROL_STATE;

void State_Init(void);
void State_Jog(POSE_AXIS axis, float value);
void State_Random(void);
void State_Go(void);
void State_Home(void);
void State_Stop(void);
void State_SetLevel(uint8_t level);
void State_Poll(void);

const AIM_POSE* State_Target(void);
CONTROL_STATE State_Get(void);
uint8_t State_Level(void);

#endif
