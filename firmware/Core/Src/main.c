/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 车载平衡滚球运动控制系统 - 主程序入口
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>

#include "hardware_config.h"
#include "maixcam.h"
#include "oled.h"
#include "key.h"
#include "control.h"
#include "motor.h"
#include "servo.h"
#include "sensor_gray.h"
#include "debug_tools.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* -------------------- 系统节拍标志 -------------------- */
volatile uint8_t g_flag_5ms = 0;       // 5ms 周期触发标志（通常用于姿态/电机 PID 控制）
volatile uint8_t g_flag_10ms = 0;      // 10ms 周期触发标志（通常用于按键/传感器/UI刷新）

/* -------------------- 系统毫秒计数 -------------------- */
volatile uint32_t g_sys_ms = 0;

/* -------------------- 调试镜像变量 -------------------- */
volatile uint32_t dg_sys_ms = 0U;    // 调试观察用系统毫秒数
volatile uint32_t dg_5ms_cnt = 0U;   // 调试观察用 5ms 任务触发次数
volatile uint32_t dg_10ms_cnt = 0U;  // 调试观察用 10ms 任务触发次数
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
//  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();

  /* USER CODE BEGIN 2 */
  
  /* 配置 PB6/PB7 为软件 I2C 开漏输出，高电平表示释放总线。 */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;     // 高速
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET); // 默认高电平
  
  /* 1. 驱动、传感器和控制状态初始化 */
  Motor_Init();
  Servo_Init();
  Sensor_Gray_Init();
  Control_Init();

  /* 2. 视觉通信、按键与显示屏初始化 */
  MaixCam_Init();
  OLED_Init();
  Key_Init();
  OLED_ShowString(1, 1, "System Ready!");

  /* 3. 启动 1ms 系统基准定时中断 */
  HAL_TIM_Base_Start_IT(&htim6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 5ms 高频控制任务（运动控制、PID计算、姿态解算） */
    if (g_flag_5ms)
    {
      g_flag_5ms = 0U;
      
      // Control_Loop_5ms(); // 运行控制闭环
    }

    /* 10ms 中频管理任务（按键扫描、UI显示更新、VOFA数据上报） */
    if (g_flag_10ms)
    {
      g_flag_10ms = 0U;
      
      Menu_Task_Processing(); // 按键、菜单和 OLED 计时显示
      // VOFA_Send_Task();  // 上报波形调试数据
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief 定时器周期中断回调函数 (TIM6 -> 1ms)
  * @param htim 当前触发中断的定时器句柄
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  static uint8_t cnt5 = 0U;
  static uint8_t cnt10 = 0U;

  if (htim->Instance == TIM6)
  {
    /* 系统时间更新 */
    g_sys_ms++;
    dg_sys_ms = g_sys_ms;

    /* 产生 5ms / 10ms 节拍 */
    cnt5++;
    cnt10++;

    if (cnt5 >= 5U)
    {
      cnt5 = 0U;
      g_flag_5ms = 1U;
      dg_5ms_cnt++;
    }

    if (cnt10 >= 10U)
    {
      cnt10 = 0U;
      g_flag_10ms = 1U;
      dg_10ms_cnt++;
      if (!DebugTools_IsActive()) {
        Control_Task_10ms();
      }
    }
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
