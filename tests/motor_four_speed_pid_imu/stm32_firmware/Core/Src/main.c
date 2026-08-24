/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "onboard_imu_test.h"
#include "motor_four_speed_pid.h"
#include "imu_window_stats.h"
#include "speed_pid_telemetry.h"
#include "buzzer_test.h"
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
#include "battery_low_voltage.h"
#endif
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
#include "rdk_v1_active_link.h"
#endif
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
#if defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT) || \
    defined(SPEED_PID_STATE_BUZZER_VARIANT)
static MotorFourSpeedPidState s_last_buzzer_state = SPEED_PID_WAITING_IMU;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
static uint32_t s_last_stage_completed_count;
#endif
#endif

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

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_UART4_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  /* 板载IMU先校准；校准完成前电机测试状态机不接受PB3启动。 */
  if (OnboardImuTest_Init() != HAL_OK)
  {
    MotorFourSpeedPid_EmergencyStop();
    Error_Handler();
  }
#ifdef SPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT
  /* 离线实车流程：上电不自动校准，第一次PB3才启动静止零偏采集。 */
  OnboardImuTest_SetManualCalibration(true);
#endif
  /* 关闭IMU模块自身日志，统一由VIB10遥测发送，避免UART4并发。 */
  OnboardImuTest_SetTelemetryEnabled(false);
  if (!MotorFourSpeedPid_Init())
  {
    MotorFourSpeedPid_EmergencyStop();
    Error_Handler();
  }
  ImuWindowStats_Init();
  SpeedPidTelemetry_Init();
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
  BatteryLowVoltage_Init();
#endif
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  if (!RdkV1ActiveLink_Init())
  {
    MotorFourSpeedPid_EmergencyStop();
    Error_Handler();
  }
#endif
#if defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT) || \
    defined(SPEED_PID_STATE_BUZZER_VARIANT)
  s_last_buzzer_state = g_speed_pid_state;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  s_last_stage_completed_count = g_speed_pid_stage_completed_count;
#endif
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
    BatteryLowVoltage_Task();
    if (BatteryLowVoltage_IsLatched())
    {
      MotorFourSpeedPid_LowVoltageStop();
    }
#endif
    OnboardImuTest_Task();
    ImuWindowStats_Task();
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    RdkV1ActiveLink_Task();
    MotorFourSpeedPid_SetRdkLinkReady(RdkV1ActiveLink_IsReady());
    if (g_speed_pid_state == SPEED_PID_RUNNING)
    {
      int16_t linear_mm_s = 0;
      int16_t angular_ddeg_s = 0;
      RdkV1ActiveLink_SetMotionArmed(true);
      if (g_rdk_v1_fault != RDK_V1_LINK_FAULT_NONE)
      {
        MotorFourSpeedPid_EmergencyStop();
      }
      else
      {
        if (g_rdk_v1_motion_kind == RDK_V1_MOTION_DISTANCE)
        {
          uint16_t motion_id = 0U;
          uint16_t distance_mm = 0U;
          uint16_t maximum_speed_mm_s = 0U;
          bool have_distance = RdkV1ActiveLink_GetDistanceCommand(
              &motion_id, &distance_mm, &maximum_speed_mm_s);
          if (!have_distance ||
              !MotorFourSpeedPid_SetRdkDistanceCommand(
                  motion_id, distance_mm, maximum_speed_mm_s))
          {
            MotorFourSpeedPid_EmergencyStop();
          }
        }
        else
        {
          (void)RdkV1ActiveLink_GetCommand(&linear_mm_s, &angular_ddeg_s);
          MotorFourSpeedPid_SetRdkCommand(linear_mm_s, angular_ddeg_s);
        }
      }
    }
    else
    {
      RdkV1ActiveLink_SetMotionArmed(false);
      MotorFourSpeedPid_SetRdkCommand(0, 0);
    }
#endif
    MotorFourSpeedPid_Task();
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    if (g_speed_pid_state == SPEED_PID_RUNNING)
    {
      RdkV1ActiveLink_SetMotionArmed(true);
    }
#endif
    SpeedPidTelemetry_Task();
#if defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT) || \
    defined(SPEED_PID_STATE_BUZZER_VARIANT)
    if (g_speed_pid_state != s_last_buzzer_state)
    {
      if (g_speed_pid_state == SPEED_PID_WAITING_START)
      {
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
        /* 电脑UI认证链路建立且IMU已就绪：一次短鸣。 */
        BuzzerTest_Beep(150U);
#else
        /* IMU校准且RDK链路就绪：三次短鸣后才可以第二次按PB3。 */
        BuzzerTest_BeepPattern(3U, 150U, 150U);
#endif
      }
      else if (g_speed_pid_state == SPEED_PID_RUNNING)
      {
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
        /* 自动进入可遥控零速待机：两次短鸣。 */
        BuzzerTest_BeepPattern(2U, 150U, 150U);
#else
        /* 动作真正开始：短鸣200 ms。 */
        BuzzerTest_Beep(200U);
#endif
      }
      else if (g_speed_pid_state == SPEED_PID_COMPLETE)
      {
        /* 正常到角度停车：长鸣600 ms。 */
        BuzzerTest_Beep(600U);
      }
      else if (g_speed_pid_state >= SPEED_PID_ABORTED)
      {
        /* 普通故障/急停：短-长重复三组，和正常完成的单长鸣明确区分。 */
        BuzzerTest_ShortLongPattern(3U, 150U, 600U, 150U);
      }
      s_last_buzzer_state = g_speed_pid_state;
    }
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (g_speed_pid_stage_completed_count != s_last_stage_completed_count)
    {
      s_last_stage_completed_count = g_speed_pid_stage_completed_count;
      if (g_speed_pid_state == SPEED_PID_RUNNING)
      {
        /* PB4中间动作段完成：短鸣150 ms；最后一段由COMPLETE长鸣。 */
        BuzzerTest_Beep(150U);
      }
    }
#endif
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
    if (BatteryLowVoltage_IsLatched())
    {
      BuzzerTest_ContinuousAlarm();
    }
#endif
    BuzzerTest_Task();
#endif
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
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

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  SpeedPidTelemetry_OnTxComplete(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  RdkV1ActiveLink_OnRxComplete(huart);
#else
  (void)huart;
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  SpeedPidTelemetry_OnUartError(huart);
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  RdkV1ActiveLink_OnUartError(huart);
#endif
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* 任何不可恢复错误先清零四路PWM和方向，再关闭中断。 */
  MotorFourSpeedPid_EmergencyStop();
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
