#include "omnidirectional.h"
#include "main.h"
#include <math.h>
#include "PID.h"
#include "can_bsp.h"
#define R 0.4f    // 车架中心到轮子距离 
#define r 0.07f    // 轮子半径 
#define PI 3.14159265f
#define RAD_TO_RPM (60.0f / (2.0f * PI))
float v1, v2, v3, v4;    // 电机转速
extern FDCAN_HandleTypeDef hfdcan1;
extern DJI_Motor_Measure_t motor1_data;
extern DJI_Motor_Measure_t motor2_data;
extern DJI_Motor_Measure_t motor3_data;
extern DJI_Motor_Measure_t motor4_data;
void wheel_Init(wheel *p)
{
    p->vx = 0;
    p->vy = 0;
    p->w = 0;
}
void js4(wheel *p)                        
{
    float vx = p->vx; // 前后线速度
    float vy = p->vy; // 左右线速度
    float w  = p->w;  // 旋转角速度
    
    float cos45 = 0.707106f; 

    // 标准 X型全向轮 运动学解算
    // 这里的正负号决定了电机的运动方向，单位统一转化为 RPM
    // 公式说明：(vx方向叠加 ± vy方向叠加 ± 旋转叠加) / 系数
    
    // 2号电机：左上角 (LF)
    v2 = ( vx + vy + w * R) / cos45 / r * RAD_TO_RPM;
    
    // 4号电机：右上角 (RF)
    v4 = ( vx - vy - w * R) / cos45 / r * RAD_TO_RPM;
    
    // 3号电机：左下角 (LR)
    v3 = ( vx - vy + w * R) / cos45 / r * RAD_TO_RPM;
    
    // 1号电机：右下角 (RR)
    v1 = ( vx + vy - w * R) / cos45 / r * RAD_TO_RPM;
}

void js3(wheel *p) 
{
    // vx: 前后速度 (前进为正)
    // vy: 左右速度 (向右为正)
    // w:  自转速度 (顺时针旋转为正)
    float vx = p->vx;
    float vy = p->vy;
    float w  = p->w;

    // 根据图示电机布局：ID3在正前，ID1在右后，ID2在左后。
    // 常数 0.866025f 即为 cos(30度) 或 sin(60度)
    
    // 1号电机 (右后) 
    // 负责推动左前/右后方向，参与自转
    v1 = (-0.866025f * vx - 0.5f * vy + w * R) / r * RAD_TO_RPM;
    
    // 2号电机 (左后)
    // 负责推动右前/左后方向，参与自转
    v2 = ( 0.866025f * vx - 0.5f * vy + w * R) / r * RAD_TO_RPM;
    
    // 3号电机 (正前)
    // 轮轴与前进方向平行，因此 vx 贡献为 0，全力负责左右平移 vy 和自转
    v3 = ( 0.0f * vx + 1.0f * vy + w * R) / r * RAD_TO_RPM; 
}

