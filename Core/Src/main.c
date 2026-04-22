/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (STM32H7 FDCAN DJI Motor Control)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "duoji.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_bsp.h"     // 引入大疆电机的 CAN 控制头文件
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "mahony_filter.h"
#include "PID.h"
#include "omnidirectional.h"
#include "sbus.h"
#include <math.h>        // 引入 math.h 用于全向轮解算
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define DT 0.001f
volatile uint8_t tick_100ms = 0;
volatile uint16_t cylinder_pulse_timer = 0; // 气缸动作倒计时 (单位: ms)
uint8_t cylinder_triggered = 0;             // 气缸单次触发状态锁
wheel chassis_target;
sbus_decoder_t my_sbus;      // 声明解码器
uint8_t sbus_rx_buffer[25];  // 声明接收数组
uint32_t sbus_irq_count = 0;   // 记录进中断的次数
uint32_t sbus_error_count = 0; // 记录发生错位的次数
extern float target_position;  // 声明在 can_bsp.c 中定义的 5号电机目标位置变量
extern int32_t motor5_total_angle; // 引入5号电机的当前实际位置，用于实现急刹车

/* [修复] 添加一个宏，用于在失控时彻底清空 PID 历史状态，防止积分风暴导致疯转 */
uint32_t servo_timer = 0;    // 用于记录时间
uint8_t servo_state = 0;     // 0: 60度, 1: 0度, 2: 返回60度
#define CLEAR_MOTOR_PID(pid) do { \
    (pid).Integral = 0.0f;        \
    (pid).Output = 0.0f;          \
    (pid).Pout = 0.0f;            \
    (pid).Iout = 0.0f;            \
    (pid).Dout = 0.0f;            \
    (pid).Err[0] = 0.0f;          \
    (pid).Err[1] = 0.0f;          \
    (pid).Err[2] = 0.0f;          \
} while(0)
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint8_t chassis_is_stopped = 0; // [新增] 底盘停止状态锁，防止主循环高频清空PID导致电调发热

// =========================================================================
// [新增] 航向锁定相关变量
// =========================================================================
PID_Info_TypeDef Chassis_Yaw_PID;
// 参数分别为: Kp, Ki, Kd, 滤波Alpha, 死区, 积分限幅, 输出限幅 (最大角速度)
// 注意：Kp(1.5f) 可能需要根据你的底盘实际重量进行微调，如果修正力度不够就调大，如果左右摇摆就调小
float Chassis_Yaw_Param[7] = {-1.8f, 0.2f, 0.3f, 0.5f, 0.2f, 0.0f, 1.5f}; 
float target_yaw = 0.0f;       // 锁定的目标航向角
uint8_t is_yaw_locked = 0;     // 锁定状态标志位
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void BMI088_Temp_Control(float Temp); // 提前声明函数
/* USER CODE BEGIN PFP */
PID_Info_TypeDef TempCtrl_PID;
PID_Info_TypeDef Motor_Speed1_PID;
PID_Info_TypeDef Motor_Speed2_PID;
PID_Info_TypeDef Motor_Speed3_PID;
PID_Info_TypeDef Motor_Speed4_PID;
PID_Info_TypeDef Motor_Speed5_PID;
PID_Info_TypeDef Motor_Position5_PID;
float imu_heating_params[7] = {25.0f, 0.2f, 70.0f, 0.0f, 0.1f, 5000.0f, 19999.0f};

// =========================================================================
// [参数适配 1000Hz 控制频率]
// 频率提高后，Kp可以略微增加保证响应，但 Ki 必须调小，防止每秒 1000 次的积分累加过快
// =========================================================================
float Motor_Speed1_Param[7] = {18.0f, 0.02f, 0.2f, 0.7f, 0.0f, 2000.0f, 16000.0f};
float Motor_Speed2_Param[7] = {18.0f, 0.02f, 0.2f, 0.7f, 0.0f, 2000.0f, 16000.0f};
float Motor_Speed3_Param[7] = {15.0f, 0.02f, 0.2f, 0.7f, 0.0f, 2000.0f, 16000.0f};
float Motor_Speed4_Param[7] = {18.0f, 0.02f, 0.2f, 0.7f, 0.0f, 2000.0f, 8000.0f};
float Motor_Speed5_Param[7] = {1.5f, 0.03f, 0.0f, 0.0f, 0.0f, 2000.0f, 16000.0f};
float Motor_Position5_Param[7] = {0.05f, 0.00f, 0.2f, 0.0f, 50.0f, 0.0f, 16000.0f};
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config();
  PeriphCommonClock_Config();
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_UART7_Init();
  MX_TIM6_Init();
  MX_TIM3_Init();
  MX_UART5_Init();
  MX_TIM7_Init(); 
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  PID_Init(&TempCtrl_PID, PID_POSITION, imu_heating_params);
  PID_Init(&Motor_Speed1_PID, PID_POSITION, Motor_Speed1_Param);
  PID_Init(&Motor_Speed2_PID, PID_POSITION, Motor_Speed2_Param);
  PID_Init(&Motor_Speed3_PID, PID_POSITION, Motor_Speed3_Param);
  PID_Init(&Motor_Speed4_PID, PID_POSITION, Motor_Speed4_Param);
  PID_Init(&Motor_Speed5_PID, PID_POSITION, Motor_Speed5_Param);
  PID_Init(&Motor_Position5_PID, PID_POSITION, Motor_Position5_Param);
  
  // [新增] 初始化航向环 PID
  PID_Init(&Chassis_Yaw_PID, PID_POSITION, Chassis_Yaw_Param);
    
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_SET);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_MOE_ENABLE(&htim1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  BMI088_Init(&hspi2, 1);
  HAL_Delay(100);
  IMU_QuaternionEKF_Init(10.0f, 0.001f, 1000.0f, 0.9996f, 0);
  
  wheel_Init(&chassis_target);
  
  // 开启中断
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7); // 开启 TIM7 1ms 中断，专门用于底盘控制
  HAL_TIM_Base_Start_IT(&htim13);
  FDCAN_Filter_Config();
  
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) { Error_Handler(); }
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) { Error_Handler(); }
  
  sbus_decoder_init(&my_sbus);  
  HAL_UART_Receive_DMA(&huart5, sbus_rx_buffer, 25);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {         
      // 100ms 超时保护机制
      if (HAL_GetTick() - my_sbus.last_rx_time > 100)
      {
          my_sbus.sbus_data_ready = false; 
          my_sbus.sbus_failsafe = true;
      }

      if (huart5.RxState != HAL_UART_STATE_BUSY_RX)
      {
          HAL_UART_Receive_DMA(&huart5, sbus_rx_buffer, 25);
      }
      
      /* ================= 遥控器指令解算 (低频跑在主循环中) ================= */
      // 状态1：失控/未解锁，底盘强制停止
      if (my_sbus.sbus_failsafe || 
          my_sbus.sbus_frame_drop || 
          !my_sbus.sbus_data_ready || 
          my_sbus.sbus_val[0] < 500) 
      {
          chassis_target.vx = 0.0f;
          chassis_target.vy = 0.0f;
          chassis_target.w = 0.0f;
          is_yaw_locked = 0; // [新增] 解除锁定防止中断中篡改w
          
          // 【修复】加入状态锁，并且清空PID时关闭TIM7中断保护，避免算出一半的数据被打断发热
          if (chassis_is_stopped == 0)
          {
              __HAL_TIM_DISABLE_IT(&htim7, TIM_IT_UPDATE);
              CLEAR_MOTOR_PID(Motor_Speed1_PID);
              CLEAR_MOTOR_PID(Motor_Speed2_PID);
              CLEAR_MOTOR_PID(Motor_Speed3_PID);
              CLEAR_MOTOR_PID(Motor_Speed4_PID);
              __HAL_TIM_ENABLE_IT(&htim7, TIM_IT_UPDATE);
              
              chassis_is_stopped = 1; // 上锁，确保只清空一次
          }
      } 
      else 
      {
          int deadband = 30; 
          int stick_ch1 = (int)my_sbus.sbus_val[0] - 1500; 
          int stick_ch2 = (int)my_sbus.sbus_val[1] - 1500; 
          int stick_ch3 = (int)my_sbus.sbus_val[2] - 1500; 
          int stick_ch4 = (int)my_sbus.sbus_val[3] - 1500; 
          
          if (abs(stick_ch1) < deadband) stick_ch1 = 0;
          if (abs(stick_ch2) < deadband) stick_ch2 = 0;
          if (abs(stick_ch3) < deadband) stick_ch3 = 0;
          if (abs(stick_ch4) < deadband) stick_ch4 = 0;

          // 5号电机位置控制
          if (my_sbus.sbus_val[6] > 1600) 
          {
              target_position = 0.0f; 
          } 
          else 
          {
              target_position = -(6.9f * 50.0f * 8192.0f ); 
          }

          // 状态2：拨杆开启，允许底盘移动
          if (my_sbus.sbus_val[5] > 1600) 
          {
              chassis_is_stopped = 0; // 解锁状态锁
              
              float max_v = 2.5f; // 最大平移速度限制 (m/s)
              float max_w = 2.0f; // 最大旋转速度限制 (rad/s)
              float raw_vx = (float)stick_ch3 / 500.0f; 
              float raw_vy = (float)stick_ch4 / 500.0f; 
              float raw_w  = (float)stick_ch1 / 500.0f; 
              
              chassis_target.vx = raw_vx * max_v; 
              chassis_target.vy = raw_vy * max_v; 
              
              // ==========================================
              // [新增] 航向锁定逻辑
              // ==========================================
              if (abs(stick_ch1) > 0) // 1. 玩家主动打摇杆旋转
              {
                  chassis_target.w = -raw_w * max_w; 
                  is_yaw_locked = 0; // 解除角度锁定，允许自由转动
              }
              else // 2. 玩家没有打旋转摇杆（只平移或静止）
              {
                  if (is_yaw_locked == 0) // 刚刚松开摇杆的瞬间
                  {
                      // 记录松开摇杆瞬间的绝对航向角 (注意: 通常使用 YawTotalAngle 防止跳变)
                      target_yaw = QEKF_INS.YawTotalAngle; 
                      is_yaw_locked = 1;                   // 上锁
                      CLEAR_MOTOR_PID(Chassis_Yaw_PID);    // 清空PID，防止顿挫
                  }
                  
                  // 注意：如果处于锁定状态，w 将会在下方的 TIM7 中断中以 1000Hz 实时重新计算覆盖
              }
          }
          // 状态3：拨杆关闭，底盘主动刹停
          else 
          {
              chassis_target.vx = 0.0f;
              chassis_target.vy = 0.0f;
              chassis_target.w = 0.0f;
              is_yaw_locked = 0; // [新增] 解除锁定防止中断中篡改w
              
              // 【修复】同样加入状态锁，避免在停止时死循环清空导致震荡
              if (chassis_is_stopped == 0)
              {
                  __HAL_TIM_DISABLE_IT(&htim7, TIM_IT_UPDATE);
                  CLEAR_MOTOR_PID(Motor_Speed1_PID);
                  CLEAR_MOTOR_PID(Motor_Speed2_PID);
                  CLEAR_MOTOR_PID(Motor_Speed3_PID);
                  CLEAR_MOTOR_PID(Motor_Speed4_PID);
                  __HAL_TIM_ENABLE_IT(&htim7, TIM_IT_UPDATE);
                  
                  chassis_is_stopped = 1; 
              }
          }
          
          // ==========================================
          // [修复] 气缸单次击发逻辑 (假设 SET 是伸出，RESET 是缩回)
          // ==========================================
          if (my_sbus.sbus_val[4] > 1600)
          { 
              if (!cylinder_triggered)
              {
                  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET); // 触发伸出
                  cylinder_pulse_timer = 80; // 定时 80ms 后在TIM7中自动拉低
                  cylinder_triggered = 1;    // 状态上锁，防止摇杆没拨下来时连续击发
              }
          } 
          else 
          {
              cylinder_triggered = 0; // 摇杆回位，解锁状态，允许下一次击发
              HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET); // 确保缩回状态安全
          }
          
          // 舵机控制
          if (my_sbus.sbus_val[7] > 1600)
          {
              Duoji_angle(40.0f);
          }
          else
          {
              Duoji_angle(-60.0f);
          }
      }
      // HAL_Delay(5); 
  /* USER CODE END WHILE */
  /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

// =========================================================================
// [核心修改] 中断回调函数集中处理
// =========================================================================
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    // === TIM6 用于 IMU 解算 ===
    if (htim->Instance == TIM6)
    {
        BMI088_Read(&BMI088);
        BMI088_Temp_Control(BMI088.Temperature);
        
        if (BMI088.Accel[0] == 0.0f && BMI088.Accel[1] == 0.0f && BMI088.Accel[2] == 0.0f)
            return; 

        IMU_QuaternionEKF_Update(
            BMI088.Gyro[0], BMI088.Gyro[1], BMI088.Gyro[2], 
            BMI088.Accel[0], BMI088.Accel[1], BMI088.Accel[2],
            0.001f
        );
    }
    // === TIM7 专门用于 1000Hz 的电机底盘 PID 闭环控制 ===
    else if (htim->Instance == TIM7)
    {
        // ==========================================
        // [新增] 航向锁定 1000Hz 实时补偿
        // ==========================================
        if (is_yaw_locked)
        {
            // 使用 PID 计算出抵消漂移需要的角速度 w。
            // 注意：如果出现补偿方向反了(底盘越转越快)，请改成 "-PID_Calculate(...)" 或者将 Kp 改为负数
            chassis_target.w = PID_Calculate(&Chassis_Yaw_PID, target_yaw, QEKF_INS.YawTotalAngle);
        }

        // 1. 严格以 1000Hz 执行运动学解算与 PID 计算
        control(&chassis_target, 3); 

        // 2. 气缸非阻塞定时缩回逻辑
        if (cylinder_pulse_timer > 0)
        {
            cylinder_pulse_timer--; // 每过 1 毫秒减 1
            
            if (cylinder_pulse_timer == 0)
            {
                // 倒计时结束，立刻拉低引脚让气缸缩回
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
            }
        }
    }
}

void USER_Tim_SetCompare(TIM_HandleTypeDef *htim,uint32_t Channel,uint16_t Compare)
{
  switch (Channel)
  {
    case TIM_CHANNEL_1: htim->Instance->CCR1 = Compare; break;
    case TIM_CHANNEL_2: htim->Instance->CCR2 = Compare; break;
    case TIM_CHANNEL_3: htim->Instance->CCR3 = Compare; break;
    case TIM_CHANNEL_4: htim->Instance->CCR4 = Compare; break;
    default:break;
  }
}

void Heat_Power_Control(uint16_t Compare)
{
    USER_Tim_SetCompare(&htim3,TIM_CHANNEL_4,Compare);
}

static void BMI088_Temp_Control(float Temp)
{
    PID_Calculate(&TempCtrl_PID,40.f,Temp);
    VAL_LIMIT(TempCtrl_PID.Output,-TempCtrl_PID.Param.LimitOutput,TempCtrl_PID.Param.LimitOutput);
    Heat_Power_Control((uint16_t)(TempCtrl_PID.Output));
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5)
    {
        sbus_irq_count++;
        sbus_parse(&my_sbus, sbus_rx_buffer, 25);
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) { Error_Handler(); }
}

void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.PLL2.PLL2M = 24;
  PeriphClkInitStruct.PLL2.PLL2N = 200;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_0;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) { Error_Handler(); }
}

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}


#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif