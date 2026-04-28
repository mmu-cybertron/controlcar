/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    : main.c
  * @brief   : Line follower – UART mode 1, position from bitmask, PID + MPU6050
  *
  * [Phase 1] 纯 PID 基础版 ✓
  * [Phase 2] 加入 MPU6050 陀螺仪角速度融合
  *   - MPU6050_GYRO_READ() 每周期调用，更新角速度
  *   - error = LSA08误差 + 角速度 × Kg
  *   - Kg 初始为 0，先跑纯 LSA08 确认正常，再慢慢加大
  *   - 新增 dbg_gyro_rate 观测变量
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "LSA08.h"
#include "MDD10A.h"
#include "mpu.h"
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* --- 速度配置 ---
 * BASE_SPEED = 200，PID 输出最大 ±100，合计最大 300 = MOTOR_PWM_MAX
 * 小车太慢 → 提高 BASE_SPEED；差速不明显 → 降低 BASE_SPEED */
#define BASE_SPEED            300

/* --- 失线保护 ---
 * 失线后保持惯性的最大时间，超过则停车 */
#define LOST_LINE_TIMEOUT_MS  200U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define USER_BUTTON  GPIOA, GPIO_PIN_4
#define LED_PC10     GPIOC, GPIO_PIN_10
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;
TIM_HandleTypeDef htim1;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_rx;

/* USER CODE BEGIN PV */
LSA08_HandleTypeDef hlsa1;
MDD10A_Motor_t motor1, motor2, motor3, motor4;

static uint32_t       last_tick = 0U;
static const uint32_t dt_ms     = 10U;           /* 控制周期 10ms = 100Hz */
static uint8_t        lsa08_rxbuf[LSA08_RXBUF_SIZE];

/* --- 失线状态 --- */
static uint32_t lost_line_tick = 0U;

/* --- Debug 观测变量（Live Expression 窗口）--- */
volatile uint8_t  dbg_sensor_mask    = 0U;
volatile uint8_t  dbg_position       = 255U;
volatile uint8_t  dbg_junction_count = 0U;
volatile uint8_t  dbg_active_sensors = 0U;
volatile float    dbg_error          = 0.0f;    /* 融合后的总误差 */
volatile float    dbg_sensor_error   = 0.0f;    /* 纯 LSA08 误差（方便对比）*/
volatile float    dbg_gyro_rate      = 0.0f;    /* 陀螺仪角速度（deg/s）*/
volatile float    dbg_integral       = 0.0f;
volatile float    dbg_derivative     = 0.0f;
volatile float    dbg_output         = 0.0f;
volatile uint32_t dbg_lost_ms        = 0U;

/* --- PID 参数 --- */
static float Kp         = 32.50f;
static float Ki         =  0.00f;
static float Kd         = 27.90f;

/* --- MPU6050 融合权重 ---
 * 调参步骤：
 *   1. 先保持 Kg = 0，用纯 LSA08 跑，确认 PID 基本稳定
 *   2. 观察 dbg_gyro_rate，确认转弯时有明显数值且正负方向正确
 *   3. 慢慢加大 Kg（建议从 0.1 开始），观察弯道是否更稳
 *   4. Kg 太大会导致直线也抖动，适可而止 */
static float Kg         =  0.00f;

static float error      =  0.0f;
static float prev_error =  0.0f;
static float integral   =  0.0f;
static const float I_MAX = 80.0f;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C2_Init(void);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static inline void uart6_print(const char *s)
{
    HAL_UART_Transmit(&huart6, (const uint8_t *)s, (uint16_t)strlen(s), 100U);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_10)
    {
        LSA08_JunctionHandler(&hlsa1);
        dbg_junction_count = hlsa1.junction_count;
    }
}

/* 上电按钮校准：开机后 2 秒内按下按钮进入 LSA08 校准模式 */
void CheckButtonCalibrate(void)
{
    uint32_t startTime    = HAL_GetTick();
    uint32_t lastBlink    = 0U;
    const uint32_t timeout       = 2000U;
    const uint32_t blinkInterval = 200U;

    while ((HAL_GetTick() - startTime) < timeout)
    {
        if ((HAL_GetTick() - lastBlink) >= blinkInterval)
        {
            HAL_GPIO_TogglePin(LED_PC10);
            lastBlink = HAL_GetTick();
        }
        if (HAL_GPIO_ReadPin(USER_BUTTON) == GPIO_PIN_RESET)
        {
            LSA08_Calibration(&hlsa1);
            HAL_Delay(8000U);
            break;
        }
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  */
int main(void)
{
    /* USER CODE BEGIN 1 */
    /* USER CODE END 1 */

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART6_UART_Init();
    MX_TIM1_Init();
    MX_I2C2_Init();

    /* USER CODE BEGIN 2 */
    last_tick = HAL_GetTick();

    /* LSA08 初始化 */
    LSA08_Init(&hlsa1, &huart6, LSA08_DEFAULT_ADDRESS);
    HAL_Delay(100U);
    LSA08_SetUARTMode(&hlsa1, 1U);
    HAL_Delay(10U);
    LSA08_DMA_Start(&hlsa1, lsa08_rxbuf, LSA08_RXBUF_SIZE);
    uart6_print("LSA08 ready\r\n");

    /* 电机初始化 */
    MDD10A_Init(&motor1, &htim1, TIM_CHANNEL_3, GPIOB, M1_DIR_PIN);
    MDD10A_Init(&motor2, &htim1, TIM_CHANNEL_4, GPIOB, M2_DIR_PIN);
    MDD10A_Init(&motor3, &htim1, TIM_CHANNEL_1, GPIOB, M3_DIR_PIN);
    MDD10A_Init(&motor4, &htim1, TIM_CHANNEL_2, GPIOB, M4_DIR_PIN);

    /* JPULSE 中断 */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    /* MPU6050 初始化（调用时小车必须静止！校准约 0.5 秒）*/
    if (MPU6050_Init() != HAL_OK)
    {
        uart6_print("MPU6050 init failed! Running without gyro.\r\n");
        /* 初始化失败：Kg 强制清零，退化为纯 LSA08 模式，不影响巡线 */
        Kg = 0.0f;
    }

    /* LSA08 校准窗口 */
    CheckButtonCalibrate();

    uart6_print("PID Start\r\n");
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        uint32_t current_tick = HAL_GetTick();

        if (current_tick - last_tick >= dt_ms)
        {
            last_tick = current_tick;

            /* ── 1. 读取传感器 ─────────────────────────────── */
            LSA08_ReadPosition(&hlsa1);
            LSA08_UpdateStateMachine(&hlsa1);

            dbg_sensor_mask    = hlsa1.last_mask;
            dbg_position       = hlsa1.last_position;
            dbg_junction_count = hlsa1.junction_count;
            dbg_active_sensors = LSA08_CountActive(hlsa1.last_mask);

            /* ── 2. 读取陀螺仪 ────────────────────────────── */
            MPU6050_GYRO_READ();
            float gyro_rate   = MPU6050_Get_GyroRate_Deg();  /* deg/s */
            dbg_gyro_rate     = gyro_rate;


            /* ── 3. 判断是否有线 ──────────────────────────── */
            if (hlsa1.last_position <= 70U)
            {
                /* 有线：重置失线计时器 */
                lost_line_tick = 0U;
                dbg_lost_ms    = 0U;

                /* ── 4. 误差计算（LSA08 + 陀螺仪融合）──────── */
                float sensor_error = (float)hlsa1.last_position - 35.0f;

                /* gyro_rate 正值 = 小车在向某方向旋转
                 * Kg > 0 时：如果小车正在转弯，陀螺仪会提前感知并加入修正
                 * 如果发现 Kg 效果反了（越加越抖），把 Kg 改成负值
                 * 建议调参顺序：Kg 从 0 → 0.1 → 0.2 → 0.3，每步观察效果 */
                error = sensor_error + gyro_rate * Kg;

                dbg_sensor_error = sensor_error;
                dbg_error        = error;

                /* ── 5. PID 计算 ─────────────────────────── */

                /* 条件积分：误差小时才累积，防止大偏差时积分饱和 */
                if (Ki != 0.0f && (error > -15.0f && error < 15.0f))
                {
                    integral += error;
                    if (integral >  I_MAX) integral =  I_MAX;
                    if (integral < -I_MAX) integral = -I_MAX;
                }
                else if (Ki == 0.0f)
                {
                    integral = 0.0f;
                }

                float derivative = error - prev_error;
                float pid_output = (Kp * error) + (Ki * integral) + (Kd * derivative);

                prev_error     = error;
                dbg_integral   = integral;
                dbg_derivative = derivative;
                dbg_output     = pid_output;

                /* ── 6. 差速输出 ─────────────────────────── */
                /* 布局（俯视）：
                 *   motor4(FL)   motor3(FR)
                 *   motor2(RL)   motor1(RR)
                 *
                 * error > 0（线偏右）→ pid_output > 0 → 右转跟线
                 * error < 0（线偏左）→ pid_output < 0 → 左转跟线 */

                int32_t base = BASE_SPEED;
                int32_t out  = (int32_t)pid_output;

                MDD10A_SetSpeed(&motor4, -(base - out));  /* FL */
                MDD10A_SetSpeed(&motor2, -(base - out));  /* RL */

                // 右侧两个轮子 (FR:motor3, RR:motor1)
                // 如果之前是 -out 导致反向，这里改为 +out
                MDD10A_SetSpeed(&motor3, -(base + out));  /* FR */
                MDD10A_SetSpeed(&motor1, -(base + out));  /* RR */
            }
            else
            {
                /* ── 7. 失线处理 ─────────────────────────── */
                if (lost_line_tick == 0U)
                {
                    lost_line_tick = current_tick;
                }

                uint32_t lost_ms = current_tick - lost_line_tick;
                dbg_lost_ms = lost_ms;

                if (lost_ms < LOST_LINE_TIMEOUT_MS)
                {
                    /* 失线 < 200ms：保持惯性，不更新电机 */
                }
                else
                {
                    /* 失线 >= 200ms：停车，重置 PID */
                    Robot_Stop(&motor1, &motor2, &motor3, &motor4);
                    integral   = 0.0f;
                    prev_error = 0.0f;
                }
            }
        }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 4;
    RCC_OscInitStruct.PLL.PLLN       = 84;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief I2C2 Initialization
  */
static void MX_I2C2_Init(void)
{
    hi2c2.Instance             = I2C2;
    hi2c2.Init.ClockSpeed      = 100000;
    hi2c2.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1     = 0;
    hi2c2.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2     = 0;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief TIM1 Initialization
  */
static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef         sClockSourceConfig   = {0};
    TIM_MasterConfigTypeDef        sMasterConfig         = {0};
    TIM_OC_InitTypeDef             sConfigOC             = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig  = {0};

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 3;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 1023;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) { Error_Handler(); }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) { Error_Handler(); }
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) { Error_Handler(); }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) { Error_Handler(); }

    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 0;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) { Error_Handler(); }
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) { Error_Handler(); }
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) { Error_Handler(); }

    sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime         = 0;
    sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) { Error_Handler(); }

    HAL_TIM_MspPostInit(&htim1);
}

/**
  * @brief USART6 Initialization
  */
static void MX_USART6_UART_Init(void)
{
    huart6.Instance          = USART6;
    huart6.Init.BaudRate     = 115200;
    huart6.Init.WordLength   = UART_WORDLENGTH_8B;
    huart6.Init.StopBits     = UART_STOPBITS_1;
    huart6.Init.Parity       = UART_PARITY_NONE;
    huart6.Init.Mode         = UART_MODE_TX_RX;
    huart6.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart6.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart6) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief DMA Initialization
  */
static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
}

/**
  * @brief GPIO Initialization
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14
                           | GPIO_PIN_4  | GPIO_PIN_5,  GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin  = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14
                          | GPIO_PIN_4  | GPIO_PIN_5;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        if (HAL_UART_GetError(huart) != HAL_UART_ERROR_NONE)
        {
            HAL_UART_DMAStop(huart);
            LSA08_DMA_Start(&hlsa1, lsa08_rxbuf, LSA08_RXBUF_SIZE);
        }
    }
}

/* USER CODE END 4 */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
