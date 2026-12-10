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
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DEADZONE      0.0f    /* ±1.5° 死区 */
#define KP_YAW       -0.25f   /* 满量程 = 11.11（每度 11.11us）*/
#define KD_YAW        -0.0f   /* D/P ≈ 0.14 */
#define KP_PITCH     -0.0f
#define KD_PITCH      -0.0f
#define OFFSET_YAW   0       /* 中位校准偏移 */
#define OFFSET_PITCH 0
#define ALPHA        0.91f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// ===============接收信号变量==============
uint8_t  rx_byte;
uint8_t  rx_buf[32];
uint8_t  rx_idx = 0;
volatile float get_yaw    = 0.0f;
volatile float get_pitch  = 0.0f;
volatile float get_dist   = 0.0f;
volatile uint8_t get_fire = 0;
volatile uint8_t get_status = 0;
volatile uint32_t last_rx_tick = 0;
// ================EMA结构体=================
// EMA的结构体
typedef struct{
  float last_out;
  uint8_t is_init;
}EmaState;

static EmaState state_pitch;
static EmaState state_yaw;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ======================EMA函数=======================
float ema_update(EmaState *state,float sample,float alpha){
  if (!state->is_init){
    state->last_out = sample;
    state->is_init = 1;
  }
  else{
    state->last_out = alpha * sample + (1.0f - alpha) * state->last_out;
  }
  return state->last_out;
}
void ema_reset(EmaState *state){
  state->is_init = 0;
  state->last_out = 0.0f;
}

// ========================UART1调整串口输出====================
#include <stdio.h>
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

int _write(int fd, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

// =======================INIT======================
static void app_start(void){
  HAL_UART_Receive_IT(&huart1,&rx_byte,1);    /* UART1 */
  HAL_Delay(600);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   /* yaw */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);   /* pitch */
  ema_reset (&state_pitch);
  ema_reset (&state_yaw);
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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  app_start();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 数据流动顺序：
    // 中断get_获得原始数据 -> 从state里面提取出来last_out -> 参与EMA滤波获取get_ _ema
    // -> 算PID的时候用get_ _ema-last_out的d_err -> 更新现在的姿态pose_ 最后驱动用

    // 记录
    static float last_out_yaw = 0.0f;
    static float last_out_pitch = 0.0f;
    static uint32_t last_showout = 0;
    uint8_t link_ok = (HAL_GetTick() - last_rx_tick) < 200;   // 200ms 内有帧
    static float pose_yaw = 1500.0f;    
    static float pose_pitch = 1500.0f;

    if (link_ok && get_status==1){
      //==================计算====================
      //计算：给Yaw、Pitch上EMA,先滤波使其目标先保持平稳
      last_out_yaw = state_yaw.last_out;
      last_out_pitch = state_pitch.last_out;    
      float get_yaw_ema = ema_update(&state_yaw,get_yaw,ALPHA);
      float get_pitch_ema = ema_update(&state_pitch,get_pitch,ALPHA);
      //计算：PD控制，调节舵机转动量，使舵机转动平稳匀速
      // yaw
      float d_err_yaw = get_yaw_ema - last_out_yaw;
      if (fabsf(d_err_yaw) > DEADZONE) {
        pose_yaw += (KP_YAW * get_yaw_ema + KD_YAW * d_err_yaw);
        if (pose_yaw < 500)  pose_yaw = 500;
        if (pose_yaw > 2500) pose_yaw = 2500;
      }
      // pitch
      float d_err_pitch = get_pitch_ema - last_out_pitch;
      if (fabsf(d_err_pitch) > DEADZONE){
        pose_pitch += (KP_PITCH * get_pitch_ema + KD_PITCH * d_err_pitch);
        if (pose_pitch < 500)  pose_pitch = 500;
        if (pose_pitch > 2500) pose_pitch = 2500;
      }
      //====================输出======================
      //非阻塞闪烁提示进度
      if (HAL_GetTick() - last_showout > 500) {      // 每 500ms 打印一次
        last_showout = HAL_GetTick();
        // printf("yaw=%.2f pitch=%.2f dist=%.3f fire=%d\r\n",g_yaw, g_pitch, g_dist, g_fire);
        HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);
      }
      //最终驱动
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (int32_t)pose_yaw);
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (int32_t)pose_pitch);
    }  
    else {
      //非阻塞快速闪烁提示未收到帧
      if (HAL_GetTick() - last_showout > 50) {      // 每 50ms 打印一次
        last_showout = HAL_GetTick();
        HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);
      }
      //缓慢移动回中位
      pose_yaw   += (1500.0f - pose_yaw)   * 0.02f;
      pose_pitch += (1500.0f - pose_pitch) * 0.02f;
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (int32_t)pose_yaw);
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (int32_t)pose_pitch);
    }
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
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1) return;
  // HAL_UART_Transmit(&huart1,&rx_byte,1,10);

  // 接收到帧
  last_rx_tick = HAL_GetTick();

  rx_buf[rx_idx++] = rx_byte;
  if (rx_idx >= 2 && rx_buf[rx_idx-2] == 0xAA && rx_buf[rx_idx-1] == 0x55) {
    rx_idx = 2;                              // 帧头对齐
  } 
  else if (rx_idx >= 18) {
    if (rx_buf[17] == 0x0D) {                // 帧尾
      uint8_t sum = 0;
      for (int i = 2; i < 16; i++) sum += rx_buf[i];
      if (sum == rx_buf[16]) {             // 校验
        float yaw, pitch, dist;
        memcpy(&yaw,   &rx_buf[2],  4);
        memcpy(&pitch, &rx_buf[6],  4);
        memcpy(&dist,  &rx_buf[10], 4);
        get_yaw   = yaw;
        get_pitch = pitch;
        get_dist  = dist;
        get_fire  = rx_buf[14];
        get_status = rx_buf[15];
      }
    }
    rx_idx = 0;
  }
  HAL_UART_Receive_IT(huart, &rx_byte, 1);     // ★ 必须重开
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    // ★ 清掉溢出标志
    __HAL_UART_CLEAR_OREFLAG(huart);

    // ★ 重新开启接收（否则永久停收）
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
}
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
