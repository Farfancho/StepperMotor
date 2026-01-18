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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdlib.h>
#include <math.h>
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

// -------- Stepper configuration (adjust these to your hardware) --------
#define MOTOR_FULL_STEPS_PER_REV  200u     // typical NEMA17 = 200
#define MICROSTEPS               32u       // DRV8825: 1,2,4,8,16,32
#define GEAR_RATIO_NUM            1u
#define GEAR_RATIO_DEN            1u

// Default step rate (Hz). With your PSC=71 setup, ARR determines this.
static volatile uint32_t g_steps_remaining = 0;
static volatile uint8_t  g_motion_active   = 0;
static uint32_t          g_step_rate_hz    = 1000;   // start at 1 kHz

// UART RX line buffer (simple command parser)
static uint8_t g_rx_byte;
static char    g_rx_line[32];
static uint8_t g_rx_len = 0;

static volatile uint8_t g_cmd_ready = 0;
static char g_cmd_line[32];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static uint32_t AngleDeg_ToSteps(float deg_abs)
{
    // steps_per_rev = full_steps * microsteps * gear_ratio
    const float steps_per_rev =
        (float)MOTOR_FULL_STEPS_PER_REV * (float)MICROSTEPS *
        ((float)GEAR_RATIO_NUM / (float)GEAR_RATIO_DEN);

    float steps = (deg_abs * steps_per_rev) / 360.0f;
    if (steps < 0.0f) steps = 0.0f;

    // round to nearest integer
    return (uint32_t)(steps + 0.5f);
}

static void delay_us_busy(uint32_t us)
{
    // rough ~1us at 72MHz (good enough for a few us)
    while (us--) {
        for (volatile uint32_t i = 0; i < 72; i++) __NOP();
    }
}

static void Stepper_SetDir(uint8_t dir)
{
    HAL_GPIO_WritePin(DIR_Pin_GPIO_Port, DIR_Pin_Pin,
                      dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us_busy(10); // 10 us
}


static void Stepper_SetStepRate_Hz(uint32_t f_hz)
{
    if (f_hz == 0) return;

    // You configured TIM3 so the counter tick is 1 MHz (PSC=71 -> 1us per count)
    // f_step = 1,000,000 / (ARR+1)
    uint32_t arr = (1000000UL / f_hz) - 1UL;
    if (arr < 1) arr = 1;
    if (arr > 0xFFFF) arr = 0xFFFF;

    __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (arr + 1) / 2); // 50% duty
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    // If ARR preload is enabled, force an update to load new values soon
    HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE);

}

static void Stepper_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    HAL_TIM_Base_Stop_IT(&htim3);

    g_motion_active = 0;
    g_steps_remaining = 0;
}

static void Stepper_StartSteps(uint32_t steps)
{
    if (steps == 0) return;

    g_steps_remaining = steps;
    g_motion_active = 1;

    // Ensure NVIC for TIM3 is enabled (in case CubeMX didn't)
    HAL_NVIC_SetPriority(TIM3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);

    Stepper_SetStepRate_Hz(g_step_rate_hz);

    // Start timer base interrupt (update interrupt) + PWM output
    HAL_TIM_Base_Start_IT(&htim3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

static void HandleCommandLine(const char *line)
{
    // Supported commands:
    //   A<deg>   e.g. A90   or A-45   (relative move)
    //   <deg>    e.g. 90 or -45       (same as A)
    //   F<hz>    e.g. F2000           (set step rate in Hz)
    //   S        stop

    if (line[0] == 'S' || line[0] == 's') {
        Stepper_Stop();
        return;
    }

    if (line[0] == 'F' || line[0] == 'f') {
        uint32_t hz = (uint32_t)strtoul(&line[1], NULL, 10);
        if (hz > 0) g_step_rate_hz = hz;
        return;
    }

    // Angle command
    float deg = 0.0f;
    if (line[0] == 'A' || line[0] == 'a') {
        deg = (float)atof(&line[1]);
    } else {
        deg = (float)atof(line);
    }

    if (deg == 0.0f) {
        // If user sends "0", this will do nothing — that's OK.
        return;
    }

    uint8_t dir = (deg >= 0.0f) ? 1 : 0;
    float deg_abs = fabsf(deg);

    uint32_t steps = AngleDeg_ToSteps(deg_abs);

    Stepper_SetDir(dir);
    Stepper_StartSteps(steps);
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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  // Start UART RX interrupt, 1 byte at a time
  HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if (g_cmd_ready) {
	          __disable_irq();
	          g_cmd_ready = 0;
	          char line[32];
	          strncpy(line, g_cmd_line, sizeof(line));
	          line[sizeof(line)-1] = '\0';
	          __enable_irq();

	          HandleCommandLine(line);   // now this runs in main context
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
    if (huart->Instance == USART1) {
        char c = (char)g_rx_byte;

        if (c == '\r') {
            // ignore CR
        } else if (c == '\n') {
            g_rx_line[g_rx_len] = '\0';

            // Copy command to a safe buffer and mark as ready
            strncpy(g_cmd_line, g_rx_line, sizeof(g_cmd_line));
            g_cmd_line[sizeof(g_cmd_line)-1] = '\0';
            g_cmd_ready = 1;

            g_rx_len = 0;

        } else {
            if (g_rx_len < (sizeof(g_rx_line) - 1)) {
                g_rx_line[g_rx_len++] = c;
            } else {
                // overflow -> reset line
                g_rx_len = 0;
            }
        }

        // Re-arm RX interrupt for next byte
        HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        if (g_motion_active && g_steps_remaining > 0) {
            g_steps_remaining--;
            if (g_steps_remaining == 0) {
                Stepper_Stop();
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
