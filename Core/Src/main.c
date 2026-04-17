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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "CANSPI.h"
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
canspi_t CanInstance;
mcp2515_t mcp2515Instance;

volatile bool ultrasonicMeasurementReady = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Callbacks */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4)
	{
		ultrasonicMeasurementReady = true;
	}
}

/* Functions for MCP2515 CAN */
void _can_spi_transmit(uint8_t *data, uint16_t size)
{
	HAL_SPI_Transmit(&hspi1, data, size, HAL_MAX_DELAY);
}

void _can_spi_receive(uint8_t *data, uint16_t size)
{
	HAL_SPI_Receive(&hspi1, data, size, HAL_MAX_DELAY);
}

void _can_spi_chip_select(bool select)
{
	if (select)
	{
		HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_RESET);
	}
	else
	{
		HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_SET);
	}
}

/* Initialize the CAN instance with the SPI function pointers */
void CAN_Init()
{
	mcp2515Instance.SPI_Transmit_Func = _can_spi_transmit;
	mcp2515Instance.SPI_Receive_Func = _can_spi_receive;
	mcp2515Instance.SPI_ChipSelect_Func = _can_spi_chip_select;

	can_init_t canInitParams = {
		.mcp2515Instance = mcp2515Instance,
		.bitRate = CAN_BIT_RATE_125K_8MHZ
	};

	CANSPI_Initialize(&CanInstance, &canInitParams);
}

void CAN_SendMessage(uint32_t id, uint8_t *data, uint8_t dlc)
{
	can_msg_t msg;
	msg.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	msg.id = id;
	msg.dlc = dlc;
	memcpy(&msg.data0, data, dlc);

	CANSPI_Transmit(&CanInstance, &msg);
}

/* HC-SR04 Ultrasonic Sensor */
void Ultrasonic_Init()
{
	// Initialize the ultrasonic sensor (if needed)
}

uint32_t Ultrasonic_Read(){
	TIM_IC_InitTypeDef sConfig = {0};
	uint32_t pulseDuration, distance_cm;
	uint32_t risiginDuration, fallingDuration;

	HAL_GPIO_WritePin(HC_TRIG_GPIO_Port, HC_TRIG_Pin, GPIO_PIN_SET); // Send trigger pulse

	sConfig.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
	sConfig.ICSelection = TIM_ICSELECTION_DIRECTTI;
	sConfig.ICPrescaler = TIM_ICPSC_DIV1;
	sConfig.ICFilter = 0;
	HAL_TIM_IC_ConfigChannel(&htim1, &sConfig, TIM_CHANNEL_4); // Configure the timer for input capture on channel 4

	ultrasonicMeasurementReady = false; // Reset the measurement ready flag
	__HAL_TIM_SET_COUNTER(&htim1, 0); // Reset the timer counter
	HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_4); // Start the timer in input capture mode

	HAL_GPIO_WritePin(HC_TRIG_GPIO_Port, HC_TRIG_Pin, GPIO_PIN_RESET); // End trigger pulse

	while(ultrasonicMeasurementReady == false); // Wait until the measurement is ready
	ultrasonicMeasurementReady = false; // Reset the flag for the next measurement
	risiginDuration = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4); // Get the captured value (pulse duration)

	sConfig.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
	HAL_TIM_IC_ConfigChannel(&htim1, &sConfig, TIM_CHANNEL_4); // Configure the timer for input capture on channel 4
	HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_4); // Start the timer in input capture mode

	while(ultrasonicMeasurementReady == false); // Wait until the measurement is ready
	fallingDuration = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4); // Get the captured value (pulse duration)

	pulseDuration = fallingDuration - risiginDuration; // Calculate the pulse duration
	distance_cm = pulseDuration * 0.0343 / 2; // Convert pulse duration to distance (speed of sound is approximately 343 m/s)

	HAL_TIM_IC_Stop_IT(&htim1, TIM_CHANNEL_4); // Stop the timer
	return distance_cm;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint32_t distance_cm;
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
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  CAN_Init();
  Ultrasonic_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  distance_cm = Ultrasonic_Read();
	  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
	  CAN_SendMessage(0x123, (uint8_t*)&distance_cm, 4);
	  HAL_Delay(100);
	  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
	  HAL_Delay(100);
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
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
