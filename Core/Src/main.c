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
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"
#include "fall_detection.h"
#include "mpu6050.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  // 鎵撳嵃鍚姩淇℃伅
  char msg[] = "Hello STM32\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);

  // 鎵弿 I2C
  MPU6050_Handle mpu;
  MPU6050_Attach(&mpu, &hi2c1, MPU6050_DEFAULT_ADDR_7BIT);
  MPU6050_ScanBus(&hi2c1, &huart1);

  // 璇诲彇 MPU6050 ID
  uint8_t id = 0;
  if (MPU6050_ReadWhoAmI(&mpu, &id) != HAL_OK)
  {
    HAL_UART_Transmit(&huart1, (uint8_t *)"WHO_AM_I read failed\r\n", 22, 100);
  }

  char buf[120];
  sprintf(buf, "WHO_AM_I = 0x%02X\r\n", id);
  HAL_UART_Transmit(&huart1, (uint8_t *)buf, strlen(buf), 100);

  if (MPU6050_Init(&mpu) != HAL_OK)
  {
    HAL_UART_Transmit(&huart1, (uint8_t *)"MPU6050 init failed\r\n", 20, 100);
  }

  int16_t ax, ay, az;
  float ax_g, ay_g, az_g;
  int pitch100, roll100;
  uint8_t led_counter = 0;

  FallDetectionContext fd_ctx;
  FallDetectionOutput fd_out;
  FallDetection_Init(&fd_ctx, NULL);

  while (1)
  {
    if (MPU6050_ReadAccelRaw(&mpu, &ax, &ay, &az) != HAL_OK)
    {
      HAL_Delay(200);
      continue;
    }

    ax_g = ax / 16384.0f;
    ay_g = ay / 16384.0f;
    az_g = az / 16384.0f;

    FallDetection_Update(&fd_ctx, ax_g, ay_g, az_g, &fd_out);

    pitch100 = (int)(fd_out.pitch * 100.0f);
    roll100 = (int)(fd_out.roll * 100.0f);

    sprintf(buf,
            "P=%d.%02d R=%d.%02d G=%d.%02d IMP=%d ST=%d FALL=%d STATE=%d CNT=%d REC=%d\r\n",
            pitch100 / 100,
            abs(pitch100 % 100),
            roll100 / 100,
            abs(roll100 % 100),
            (int)(fd_out.total_g * 100) / 100,
            abs(((int)(fd_out.total_g * 100)) % 100),
            fd_out.impact_detected,
            fd_out.still_flag,
            fd_out.fall_detected,
            fd_out.fall_state,
            fd_out.confirm_count,
            fd_out.recover_flag);

    HAL_UART_Transmit(&huart1, (uint8_t *)buf, strlen(buf), 100);
  /* USER CODE END WHILE */

  led_counter++;

  if (fd_out.fall_detected)
  {
    if (led_counter >= 1)
    {
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      led_counter = 0;
    }
  }
  else
  {
    if (led_counter >= 3)
    {
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      led_counter = 0;
    }
  }

  HAL_Delay(200);

  /* USER CODE BEGIN 3 */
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



