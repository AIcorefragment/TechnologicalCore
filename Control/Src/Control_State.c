#include "Control_State.h"
#include "Control_Init.h"
#include "Control_Motor.h"
#include "Control_Pose.h"
#include "Motor.h"
#include "main.h"
#include "stdlib.h"

static AIM_POSE target;
static CONTROL_STATE state = STATE_IDLE;
static uint8_t level = 1;

void State_Init(void){
    target = Pose_Default();
    state = STATE_IDLE;
    level = 1;

    srand(HAL_GetTick());
}

void State_Jog(POSE_AXIS axis,float value){
    Pose_Set(&target,axis,value);
    target = Pose_Clamp(target, level);

    if (state != STATE_RUNNING && state != STATE_STOPPED){
        state = STATE_READY;
    }
}

void State_Random(void){
    target = Pose_Random(level);
    state = STATE_READY;
}

void State_Go(void){
    state = STATE_RUNNING;
    Motor_On();
}

void State_Home(void){
    Motor_On();
    for (int i=0;i<MNUM;i++){
        Joint_SetAngle(i, 0.0f);
    }
    state = STATE_RUNNING;
}

void State_Stop(void){
    Motor_Off();
    state = STATE_STOPPED;
}

void State_SetLevel(uint8_t level_in){
    if (level_in<1)level_in = 1;
    if (level_in>4)level_in = 4;

    level = level_in;
    target = Pose_Clamp(target,level);
}

void State_Poll(void){
    if (state == STATE_RUNNING){
        Motor_DriveTo(&target);
    }
}

const AIM_POSE *State_Target(void){return &target;}
CONTROL_STATE State_Get(void){return state;}
uint8_t State_Level(void){return level;}
