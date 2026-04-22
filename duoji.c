#include "tim.h"
#define SERVO_MIN_PULSE 500
#define SERVO_MAX_PULSE 2500
#define SERVO_PULSE_RANGE (SERVO_MAX_PULSE - SERVO_MIN_PULSE)


void Duoji_angle(float angle)
{
    // 1. 角度限幅 (0 ~ 180)
    if (angle < 0.0f) { angle = 0.0f; }
    else if (angle > 180.0f) { angle = 180.0f; }
    
    // 2. 计算脉冲宽度 (CCR值)
    // 正向映射: (0度 -> 500, 180度 -> 2500)
    uint16_t pulse = (uint16_t)(SERVO_MIN_PULSE + (angle / 180.0f) * SERVO_PULSE_RANGE);
    
    // 如果需要反向映射，请注释上面那行，使用下面这行：
    // uint16_t pulse = (uint16_t)(SERVO_MAX_PULSE - (angle / 180.0f) * SERVO_PULSE_RANGE);
    
    // 3. 输出 PWM
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}