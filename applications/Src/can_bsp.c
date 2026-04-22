#include "can_bsp.h"
#include "fdcan.h"
#include "PID.h"
#include "omnidirectional.h"
#include "sbus.h" // [新增] 引入 sbus.h，以便获取遥控器连接状态

// ================= 全局变量定义 =================
int32_t motor5_total_angle = 0; // 5号电机累计角度
uint16_t last_angle5 = 0;       // 上一次的机械角度
uint8_t motor5_is_init = 0;     // [新增] 5号电机首次上电初始化标志

// 目标位置：10圈 * 减速比19 * 8192编码器线数
float target_position;

DJI_Motor_Measure_t motor1_data;
DJI_Motor_Measure_t motor2_data;
DJI_Motor_Measure_t motor3_data;
DJI_Motor_Measure_t motor4_data;
DJI_Motor_Measure_t motor5_data;
extern FDCAN_HandleTypeDef hfdcan1;
extern sbus_decoder_t my_sbus; // [新增] 引入遥控器数据结构体


/**
 * @brief 5号电机累计角度更新函数 (处理过零跳变)
 * @note  必须在控制循环计算PID前调用
 */
void Update_Motor5_Total_Angle(void) {
    // 计算当前角度与上次角度的差值
    int16_t res = motor5_data.angle - last_angle5;
    
    // 处理过零跳变（判别电机是顺时针还是逆时针转过了一圈）
    if (res < -4096)      motor5_total_angle += (res + 8192); // 顺时针转过零点
    else if (res > 4096)  motor5_total_angle += (res - 8192); // 逆时针转过零点
    else                  motor5_total_angle += res;          // 正常范围内
    
    last_angle5 = motor5_data.angle;
}

/**
 * @brief FDCAN 接收滤波器配置
 */
void FDCAN_Filter_Config(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置为接收所有标准帧
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 必须存入 FIFO0
    sFilterConfig.FilterID1 = 0x0000;
    sFilterConfig.FilterID2 = 0x0000; // 掩码全0：放行所有标准帧

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }
    
    // 拒绝所有的远程帧和扩展帧
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
}

/**
 * @brief FDCAN 接收中断回调函数 (解析电机反馈)
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    // 判断是否是 FIFO0 收到新消息引起的中断
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[8];

        // 提取 FIFO0 中的数据
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            // 判断是否为 1号电机 的反馈报文
            if (RxHeader.Identifier == 0x201)
            {
                motor1_data.angle         = (RxData[0] << 8) | RxData[1];
                int16_t raw_speed1 = (int16_t)((RxData[2] << 8) | RxData[3]);
                motor1_data.speed_rpm = (float)raw_speed1 / 19.0f;
                motor1_data.given_current = (RxData[4] << 8) | RxData[5];
                motor1_data.temperature   = RxData[6];
            }
            else if (RxHeader.Identifier == 0x202)
            {
                motor2_data.angle         = (RxData[0] << 8) | RxData[1];
                int16_t raw_speed2 = (int16_t)((RxData[2] << 8) | RxData[3]);
                motor2_data.speed_rpm = (float)raw_speed2 / 19.0f;
                motor2_data.given_current = (RxData[4] << 8) | RxData[5];
                motor2_data.temperature   = RxData[6];
            }
            else if (RxHeader.Identifier == 0x203)
            {
                motor3_data.angle         = (RxData[0] << 8) | RxData[1];
                int16_t raw_speed3 = (int16_t)((RxData[2] << 8) | RxData[3]);
                motor3_data.speed_rpm = (float)raw_speed3 / 19.0f;
                motor3_data.given_current = (RxData[4] << 8) | RxData[5];
                motor3_data.temperature   = RxData[6];
            }
            else if (RxHeader.Identifier == 0x204)
            {
                motor4_data.angle         = (RxData[0] << 8) | RxData[1];
                int16_t raw_speed4 = (int16_t)((RxData[2] << 8) | RxData[3]);
                motor4_data.speed_rpm = (float)raw_speed4 / 19.0f;
                motor4_data.given_current = (RxData[4] << 8) | RxData[5];
                motor4_data.temperature   = RxData[6];
            }
            else if (RxHeader.Identifier == 0x205)
            {
                motor5_data.angle         = (RxData[0] << 8) | RxData[1];
                int16_t raw_speed5 = (int16_t)((RxData[2] << 8) | RxData[3]);
                motor5_data.speed_rpm = (float)raw_speed5 / 19.0f;
                motor5_data.given_current = (RxData[4] << 8) | RxData[5];
                motor5_data.temperature   = RxData[6];

                // ==========================================
                // 【修复核心 1：上电第一帧对齐保护】
                // 防止 initial `last_angle5=0` 与实际上电角度产生巨大差值而疯转
                // ==========================================
                if (motor5_is_init == 0) 
                {
                    last_angle5 = motor5_data.angle; // 同步初始物理角度
                    motor5_total_angle = 0;          // 累计角度视为 0
                    target_position = 0.0f;          // 目标位置与当前位置对齐
                    motor5_is_init = 1;              // 标记为已初始化
                }
            }
        }
    }
}

/**
 * @brief  向大疆电调发送控制电流 (支持 1~8 号电机)
 */
void DJI_Motor_Send_Current(FDCAN_HandleTypeDef *hfdcan, 
                            int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4,
                            int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8];

    // --- 基础配置 (大疆电调必须用 Classic CAN 格式) ---
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;     
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;      
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // ==========================================
    // 第一帧：控制 1~4 号电机 (ID: 0x200)
    // ==========================================
    TxHeader.Identifier = 0x200; 
    
    TxData[0] = (uint8_t)(motor1 >> 8); 
    TxData[1] = (uint8_t)(motor1);      
    TxData[2] = (uint8_t)(motor2 >> 8);
    TxData[3] = (uint8_t)(motor2);
    TxData[4] = (uint8_t)(motor3 >> 8);
    TxData[5] = (uint8_t)(motor3);
    TxData[6] = (uint8_t)(motor4 >> 8);
    TxData[7] = (uint8_t)(motor4);

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TxData);

    // ==========================================
    // 第二帧：控制 5~8 号电机 (ID: 0x1FF)
    // ==========================================
    TxHeader.Identifier = 0x1FF; 
    
    TxData[0] = (uint8_t)(motor5 >> 8); 
    TxData[1] = (uint8_t)(motor5);      
    TxData[2] = (uint8_t)(motor6 >> 8);
    TxData[3] = (uint8_t)(motor6);
    TxData[4] = (uint8_t)(motor7 >> 8);
    TxData[5] = (uint8_t)(motor7);
    TxData[6] = (uint8_t)(motor8 >> 8);
    TxData[7] = (uint8_t)(motor8);

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TxData);
}

/**
 * @brief 核心控制函数 (跑在 1000Hz 定时器中断中)
 */
void control(wheel *p, int nm)
{           
    // ==========================================
    // 5号电机：多圈位置环+速度环串级控制
    // ==========================================
    // 1. 更新累计角度
    Update_Motor5_Total_Angle();

    // 2. 位置环：输入目标累计角度和当前累计角度，输出目标转速
    float target_speed5 = PID_Calculate(&Motor_Position5_PID, target_position, (float)motor5_total_angle);

    // 3. 速度环：输入目标转速和当前电机实际转速，输出电流/电压值
    float control_current5 = PID_Calculate(&Motor_Speed5_PID, target_speed5, (float)motor5_data.speed_rpm);

    // ==========================================
    // 【修复核心 2：失控强制断电保护】
    // ==========================================
    if (my_sbus.sbus_failsafe || !my_sbus.sbus_data_ready) 
    {
        // 遥控器掉线或未连接时，强制5号电机电流归零，释放动力
        control_current5 = 0.0f;
    }

    // ==========================================
    // 1~4号底盘电机：速度环控制
    // ==========================================
    float out1 = 0.0f;
    float out2 = 0.0f;
    float out3 = 0.0f;
    float out4 = 0.0f;

    if (nm == 4) 
    {
        js4(p);
        out1 = PID_Calculate(&Motor_Speed1_PID, v1, motor1_data.speed_rpm);
        out2 = PID_Calculate(&Motor_Speed2_PID, v2, motor2_data.speed_rpm); 
        out3 = PID_Calculate(&Motor_Speed3_PID, v3, motor3_data.speed_rpm);
        out4 = PID_Calculate(&Motor_Speed4_PID, v4, motor4_data.speed_rpm);
    } 
    else if(nm == 3) 
    {
        js3(p); 
        out1 = PID_Calculate(&Motor_Speed1_PID, v1, motor1_data.speed_rpm);
        out2 = PID_Calculate(&Motor_Speed2_PID, v2, motor2_data.speed_rpm); 
        out3 = PID_Calculate(&Motor_Speed3_PID, v3, motor3_data.speed_rpm);
        out4 = 0.0f; // 三轮模式下强制屏蔽4号电机的底盘输出
    }
    
    // ==========================================
    // 将所有电流计算结果打包发送给CAN
    // ==========================================
    DJI_Motor_Send_Current
    (
        &hfdcan1, 
        (int16_t)out1,
        (int16_t)out2,
        (int16_t)out3,
        (int16_t)out4, 
        (int16_t)control_current5, 
        0, 0, 0
    );
}

