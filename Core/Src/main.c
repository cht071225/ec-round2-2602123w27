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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "bsp_key.h"
#include "bsp_led.h"
#include "bsp_pwm.h"
#include "bsp_uart.h"
#include "bsp_usb_cdc.h"
#include "attitude.h"
#include "interp.h"
#include "joint_cfg.h"
#include "motion.h"
#include "selfcheck.h"
#include "servo_map.h"
#include "telemetry.h"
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
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* LED 是否处于 1Hz 闪烁状态（按键可切换） */
static bool     s_led_blink_enabled = true;
static uint32_t s_led_last_tick     = 0U;

/* T2 演示：每次按键让四轴一起走到下一个预设姿态（含越限姿态） */
static const int16_t s_test_poses[][JOINT_NUM] = {
  {  900,   900,   900,   900 },   /* 全中位 */
  {    0,     0,     0,     0 },   /* 全部最小 */
  { 1800,  1800,  1800,  1800 },   /* 全部最大 */
  { 1200,   600,  1500,   300 },   /* 混合，验证比例插补 */
  { 2000,  2000,  2000,  2000 },   /* 越限，应被钳到 1800 */
};
#define TEST_POSE_NUM (sizeof(s_test_poses) / sizeof(s_test_poses[0]))
static uint32_t s_pose_index = 0U;

/* 1ms 节拍（运动层）与 5ms 节拍（插补层，200Hz） */
static uint32_t s_motion_tick = 0U;
static uint32_t s_interp_tick = 0U;

/* 20ms 节拍（姿态层，50Hz）与 500ms 打印节拍 */
static uint32_t s_att_tick = 0U;
static uint32_t s_att_log_tick = 0U;

/* 插补质量统计：本次运动中相邻两拍的最大角度增量 */
static int16_t  s_prev_pos[JOINT_NUM];
static int16_t  s_max_step_deg10;
static bool     s_tracking = false;

/* 调试输出只走 USART1（物理串口）。
 * 任务书 T5a 明确要求 USB 上只走定长二进制协议帧，不得用 printf。 */
static void log_line(const char *text)
{
  bsp_uart_puts(text);
}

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
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  /* 板级初始化：LED 默认熄灭，按键补上内部上拉并记录初始状态 */
  bsp_led_init();
  bsp_key_init();

  /* 舵机 PWM：启动四路并把脉宽置为中位，避免上电乱抖 */
  bsp_pwm_init();

#ifdef APP_SERVO_DIR_TEST
  /* ===== 纯舵机方向测试模式 =====
   * 只输出 PWM，不进入插补/回零/限位/协议任何逻辑。
   * 四路一起以 20°/s 在 0°<->180° 往复，用于目视检查舵机方向与行程。
   * 退出：重新用不带 -DSERVO_DIR_TEST 的配置编译并烧录。 */
  {
    /* 安全启动：复位后先只输出中位 90°（离机构静止位置最近，跳变最小），
     * 收到按键才开始在设定范围内往复，避免上电瞬间猛冲。 */
    const int16_t step     = 1;
    const int16_t test_min = 850;    /* 85.0° */
    const int16_t test_max = 950;    /* 95.0° */

    int16_t  deg     = 900;          /* 先停在中位 */
    int8_t   dir     = 1;
    bool     started = false;
    bool     at_end  = true;         /* 未启动时视为停在端点 */
    uint32_t end_t   = 0U;

    for (;;) {
      bsp_key_poll();

      if (!started) {
        /* 未启动：只保持中位脉宽，完全不动 */
        for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
          servo_map_result_t r = servo_map_deg10_to_us(&g_joint_cfg[j].map, deg);
          bsp_pwm_set_us(j, r.us);
        }
        if (bsp_key_pressed_event()) {
          started = true;
          at_end  = false;
          dir     = 1;               /* 按键后从 90° 开始向上扫 */
          end_t   = HAL_GetTick();
        }
        HAL_Delay(20);
        continue;
      }

      if (bsp_key_pressed_event()) {
        at_end = false;
        dir    = (int8_t)(-dir);
      }

      for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        servo_map_result_t r = servo_map_deg10_to_us(&g_joint_cfg[j].map, deg);
        bsp_pwm_set_us(j, r.us);
      }

      if (!at_end) {
        deg = (int16_t)(deg + (int16_t)(dir * step));
        if (deg >= test_max) { deg = test_max; at_end = true; end_t = HAL_GetTick(); }
        if (deg <= test_min) { deg = test_min; at_end = true; end_t = HAL_GetTick(); }
      } else if ((HAL_GetTick() - end_t) >= 30000U) {
        at_end = false;
        dir    = (int8_t)(-dir);
      }

      HAL_Delay(20);
    }
  }
#endif

  /* 运动层初始化：四轴归到行程起点，并立即启动上电回零（T3 要求） */
  motion_init();
  interp_init();
  telemetry_init();
  s_motion_tick = HAL_GetTick();
  s_interp_tick = HAL_GetTick() / 5U;

  /* 姿态传感器初始化：必须在机械臂静止时做零偏校准（T4 要求） */
  if (attitude_init()) {
    log_line("IMU: MPU6050 ready, calibration done\r\n");
  } else {
    /* 上电没接传感器：只提示，不冻结运动（运行中失联才进安全态） */
    log_line("IMU: MPU6050 not found, attitude disabled\r\n");
  }
  s_att_tick     = HAL_GetTick() / 20U;
  s_att_log_tick = HAL_GetTick();

  /* 开机自检：打印工程名 / 系统时钟 / 复位原因（T0 要求） */
  selfcheck_run();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 1ms 节拍：驱动运动层推进。用 while 补齐，避免某次循环变慢导致丢步 */
    uint32_t now_ms = HAL_GetTick();
    while (s_motion_tick != now_ms) {
      s_motion_tick++;
      motion_tick_1ms();
    }

    /* 5ms 节拍：插补层，200Hz（任务书 T2 要求不低于 200Hz） */
    if ((now_ms / 5U) != s_interp_tick) {
      s_interp_tick = now_ms / 5U;
      if (interp_is_busy()) {
        interp_tick_5ms();

        /* 统计相邻两拍的关节角增量，用于证明"没有阶跃" */
        if (s_tracking) {
          for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
            int16_t pos = motion_get_actual_deg10(j);
            int16_t d   = (int16_t)(pos - s_prev_pos[j]);
            if (d < 0) { d = (int16_t)(-d); }
            if (d > s_max_step_deg10) {
              s_max_step_deg10 = d;
            }
            s_prev_pos[j] = pos;
          }
        }

        /* 运动结束，输出质量报告 */
        if (!interp_is_busy() && s_tracking) {
          s_tracking = false;
          char rep[128];
          (void)snprintf(rep, sizeof(rep),
                         "T2 done: %lums, max step=%d.%ddeg/tick, status=0x%02X\r\n",
                         (unsigned long)interp_get_last_duration_ms(),
                         s_max_step_deg10 / 10, s_max_step_deg10 % 10,
                         motion_get_status());
          log_line(rep);
        }
      }
    }

    /* 20ms 节拍：姿态传感器 50Hz（T4）+ 状态帧上报 50Hz（T5a） */
    if ((now_ms / 20U) != s_att_tick) {
      s_att_tick = now_ms / 20U;
      (void)attitude_update();
      telemetry_tick_20ms();

      /* I²C 故障：冻结运动并置故障位；恢复后自动解除 */
      if (attitude_is_fault()) {
        if (!motion_is_fault()) {
          motion_set_fault(true);
          log_line("IMU: fault detected, motion frozen\r\n");
        }
      } else if (motion_is_fault()) {
        motion_set_fault(false);
        log_line("IMU: recovered, motion resumed\r\n");
      }
    }

    /* 每 500ms 打印「目标角 vs 实测倾角」（T4 要求同时显示） */
    if ((now_ms - s_att_log_tick) >= 500U) {
      s_att_log_tick = now_ms;
      int16_t tgt = motion_get_target_deg10(JOINT_SHOULDER);
      int16_t pit = attitude_get_pitch_deg10();
      char    imu[128];
      (void)snprintf(imu, sizeof(imu),
                     "T4: tgt=%s%d.%ddeg pitch=%s%d.%ddeg status=0x%02X\r\n",
                     (tgt < 0) ? "-" : "", (tgt < 0 ? -tgt : tgt) / 10, (tgt < 0 ? -tgt : tgt) % 10,
                     (pit < 0) ? "-" : "", (pit < 0 ? -pit : pit) / 10, (pit < 0 ? -pit : pit) % 10,
                     motion_get_status());
      log_line(imu);
    }

    /* 按键消抖：每次循环都采样一次，内部按时间窗口去抖 */
    bsp_key_poll();

    /* 按下事件：翻转 LED（T0），并让四轴一起走到下一个预设姿态（T2/T3） */
    if (bsp_key_pressed_event()) {
      s_led_blink_enabled = !s_led_blink_enabled;
      if (!s_led_blink_enabled) {
        bsp_led_on();   /* 停止闪烁时保持点亮，肉眼可直接看到状态变化 */
      }

      const int16_t *pose = s_test_poses[s_pose_index];
      s_pose_index = (s_pose_index + 1U) % TEST_POSE_NUM;

      /* 先过软限位（越限会被钳位），再交给插补层 */
      int16_t target[JOINT_NUM];
      bool    any_clamped = false;
      for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        if (motion_set_target_deg10(j, pose[j])) {
          any_clamped = true;
        }
        target[j] = motion_get_target_deg10(j);
      }

      /* 记录起始位置，准备统计单拍增量 */
      for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        s_prev_pos[j] = motion_get_actual_deg10(j);
      }
      s_max_step_deg10 = 0;
      s_tracking = true;

      /* S 曲线，期望 800ms 到位；实际时间受速度/加速度上限约束 */
      (void)interp_start(target, 800U, INTERP_PROFILE_SCURVE);

      char line[160];
      (void)snprintf(line, sizeof(line),
                     "KEY: pose#%lu target(%d,%d,%d,%d)%s, plan=%lums\r\n",
                     (unsigned long)((s_pose_index + TEST_POSE_NUM - 1U) % TEST_POSE_NUM),
                     target[0], target[1], target[2], target[3],
                     any_clamped ? " [CLAMPED]" : "",
                     (unsigned long)interp_get_last_duration_ms());
      log_line(line);
    }

    /* 1Hz 心跳：每 500ms 翻转一次，一个完整周期 1s */
    if (s_led_blink_enabled) {
      uint32_t now = HAL_GetTick();
      if ((now - s_led_last_tick) >= APP_LED_HALF_PERIOD_MS) {
        s_led_last_tick = now;
        bsp_led_toggle();
      }
    }

    /* USB 上只发定长二进制协议帧（T5a），文字信息不进 USB */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY_Pin */
  GPIO_InitStruct.Pin = KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(KEY_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
