#ifndef __CAN_BSP_H
#define __CAN_BSP_H

#include "main.h"
#include "fdcan.h" // 必须包含 fdcan 的 HAL 库头文件

/* ---------------- 类型定义 ---------------- */
// 大疆电机反馈数据结构体


/* ---------------- 外部变量声明 ---------------- */
// 声明为 extern，让 main.c 或其他文件也能读取电机数据

/* ---------------- 函数声明 ---------------- */
/**
 * @brief 配置 FDCAN 的接收滤波器
 */
void FDCAN_Filter_Config(void);

/**
 * @brief 向大疆电机发送控制电流 (控制电调 ID 1~4)
 * @param hfdcan FDCAN句柄
 * @param motor1 1号电机电流值 (-16384 ~ 16384)
 * @param motor2 2号电机电流值
 * @param motor3 3号电机电流值
 * @param motor4 4号电机电流值
 */
void DJI_Motor_Send_Current(FDCAN_HandleTypeDef *hfdcan, 
                            int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4,
                            int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8);
void Control_Task(void) ;
// 实例化全局变量，存放电机实时数据
typedef struct {
    uint16_t angle;         // 转子机械角度 (0 ~ 8191)
    int16_t  speed_rpm;     // 转子转速 (RPM)
    int16_t  given_current; // 实际转矩电流
    uint8_t  temperature;   // 电机温度 (°C)
} DJI_Motor_Measure_t;

#endif /* __CAN_BSP_H */
