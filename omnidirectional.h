#ifndef __OMNIDIRECTIONAL_H
#define __OMNIDIRECTIONAL_H

#include "can_bsp.h"
#include "PID.h"     // 引入PID头文件以使用 PID_Info_TypeDef

typedef struct {
    float vx; // 前后速度 (前进为正)
    float vy; // 左右速度 (向右为正)
    float w;  // 旋转角速度 (顺时针为正)
} wheel;

void wheel_Init(wheel *p);  // 修正了拼写，保持与.c文件一致
void js4(wheel *p);
void js3(wheel *p);
void Chassis_PID_Init(void);
void control(wheel *p, int nm);
extern float v1, v2, v3, v4;
#endif