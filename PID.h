#ifndef __PID_H
#define __PID_H

#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#define PID_PARAMETER_NUM 7

/* 限幅宏 */
#ifndef VAL_LIMIT
#define VAL_LIMIT(val, min, max) \
    do {                         \
        if ((val) <= (min)) (val) = (min); \
        else if ((val) >= (max)) (val) = (max); \
    } while (0)
#endif

typedef enum {
    PID_ERROR_NONE = 0U,
    PID_FAILED_INIT,
    PID_CALC_NANINF
} PID_Status_e;

typedef enum {
    PID_Type_None = 0U,
    PID_POSITION,
    PID_VELOCITY
} PID_Type_e;

typedef struct {
    float Alpha;
    float LastOut;
} LowPassFilter1p_t;

typedef struct {
    float KP; float KI; float KD;
    float Alpha;
    float Deadband;
    float LimitIntegral;
    float LimitOutput;
} PID_Param_TypeDef;

typedef struct {
    PID_Status_e Status;
    uint32_t ErrorCount;
} PID_ErrorHandler_TypeDef;

/* 前置声明结构体 */
struct PID_Info_t;
typedef struct PID_Info_t PID_Info_TypeDef;

struct PID_Info_t {
    PID_Type_e Type;
    PID_Param_TypeDef Param;
    float Target;
    float Measure;
    float Err[3];
    float Pout; float Iout; float Dout;
    float Integral;
    float Output;
    LowPassFilter1p_t Dout_LPF;
    PID_ErrorHandler_TypeDef ERRORHandler;

    /* 函数指针：注意这里要使用 struct 关键字或确保别名已定义 */
    void (*PID_Calc_Clear)(struct PID_Info_t *PID);
    PID_Status_e (*PID_Param_Init)(struct PID_Info_t *PID, float Param[PID_PARAMETER_NUM]);
};

/* 函数声明 */
void PID_Init(PID_Info_TypeDef *PID, PID_Type_e Type, float Param[PID_PARAMETER_NUM]);
float PID_Calculate(PID_Info_TypeDef *PID, float Target, float Measure);

/* 低通滤波器的简单实现（防止链接报错） */
static inline void LowPassFilter1p_Init(LowPassFilter1p_t *lpf, float alpha) {
    lpf->Alpha = alpha;
    lpf->LastOut = 0;
}

static inline float LowPassFilter1p_Update(LowPassFilter1p_t *lpf, float input) {
    lpf->LastOut = lpf->Alpha * input + (1.0f - lpf->Alpha) * lpf->LastOut;
    return lpf->LastOut;
}
void Heat_Power_Control(uint16_t Compare);
static void BMI088_Temp_Control(float Temp);
extern PID_Info_TypeDef TempCtrl_PID;
extern PID_Info_TypeDef Motor_Speed1_PID;
extern PID_Info_TypeDef Motor_Speed2_PID;
extern PID_Info_TypeDef Motor_Speed3_PID;
extern PID_Info_TypeDef Motor_Speed4_PID;
extern PID_Info_TypeDef Motor_Speed5_PID;
extern PID_Info_TypeDef Motor_Speed6_PID;
extern PID_Info_TypeDef Motor_Speed7_PID;
extern PID_Info_TypeDef Motor_Speed8_PID;
extern PID_Info_TypeDef Motor_Position5_PID;
#endif
