/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "cmsis_os.h"
#include "adc.h"
#include "can.h"
#include "crc.h"
#include "dac.h"
#include "dma.h"
#include "i2c.h"
#include "rng.h"
#include "rtc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "robot.h"
#include "bsp_log.h"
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
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#ifdef MINIMAL_CAN2_DIAG
/* Isolated diagnostic image: no RTOS, remote, IMU, USB, shooter or LQR task.
 * The default output is zero; a DAP-requested pulse requires fresh feedback. */
volatile uint32_t diag_can2_marker = 0x43414e32U;
volatile uint32_t diag_can2_heartbeat;
volatile uint32_t diag_can2_init_stage;
volatile uint32_t diag_can2_rx_count;
volatile uint32_t diag_can2_pitch_rx_count;
volatile uint32_t diag_can2_other_rx_count;
volatile uint32_t diag_can2_last_pitch_rx_ms;
volatile uint32_t diag_can2_tx_ok_count;
volatile uint32_t diag_can2_tx_fail_count;
volatile uint32_t diag_can2_esr;
volatile uint32_t diag_can2_tsr;
volatile uint32_t diag_can2_rf0r;
volatile uint32_t diag_can2_last_std_id;
volatile uint16_t diag_can2_pitch_encoder;
volatile int16_t diag_can2_pitch_rpm;
volatile int16_t diag_can2_pitch_current;
volatile int16_t diag_can2_pulse_code;
volatile uint32_t diag_can2_pulse_duration_ms;

static int MinimalCan2DiagMain(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_CAN1_Init(); /* bxCAN2 shares CAN1 clock/filter controller. */
  MX_CAN2_Init();
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 14;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = CAN_FILTER_ENABLE;
  filter.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan2, &filter) != HAL_OK)
    diag_can2_init_stage = 1;
  else {
    SET_BIT(CAN2->MCR, CAN_MCR_NART); /* no indefinite no-ACK retries */
    if (HAL_CAN_Start(&hcan2) != HAL_OK)
      diag_can2_init_stage = 2;
    else
      diag_can2_init_stage = 3;
  }
  CAN_TxHeaderTypeDef tx = {0};
  tx.StdId = 0x1FFU;
  tx.IDE = CAN_ID_STD;
  tx.RTR = CAN_RTR_DATA;
  tx.DLC = 8;
  uint8_t data[8] = {0};
  uint32_t last_tx_ms = HAL_GetTick();
  uint32_t pulse_end_ms = 0;
  for (;;) {
    const uint32_t now = HAL_GetTick();
    diag_can2_heartbeat++;
    diag_can2_esr = CAN2->ESR;
    diag_can2_tsr = CAN2->TSR;
    diag_can2_rf0r = CAN2->RF0R;
    if (diag_can2_init_stage == 3) {
      CAN_RxHeaderTypeDef rx;
      uint8_t received[8];
      while (HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) != 0U) {
        if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &rx, received) != HAL_OK)
          break;
        diag_can2_rx_count++;
        diag_can2_last_std_id = rx.StdId;
        if (rx.IDE == CAN_ID_STD && rx.StdId == 0x206U && rx.DLC >= 6U) {
          diag_can2_pitch_rx_count++;
          diag_can2_last_pitch_rx_ms = now;
          diag_can2_pitch_encoder = (uint16_t)((received[0] << 8) | received[1]);
          diag_can2_pitch_rpm = (int16_t)((received[2] << 8) | received[3]);
          diag_can2_pitch_current = (int16_t)((received[4] << 8) | received[5]);
        } else
          diag_can2_other_rx_count++;
      }
      if (diag_can2_pulse_duration_ms != 0U) {
        uint32_t duration = diag_can2_pulse_duration_ms;
        diag_can2_pulse_duration_ms = 0U;
        if (duration > 100U) duration = 100U;
        pulse_end_ms = now + duration;
      }
      if ((uint32_t)(now - last_tx_ms) >= 50U) {
        int16_t code = 0;
        if ((int32_t)(pulse_end_ms - now) > 0 &&
            diag_can2_pitch_rx_count != 0U &&
            (uint32_t)(now - diag_can2_last_pitch_rx_ms) < 30U) {
          code = diag_can2_pulse_code;
          if (code > 512) code = 512;
          if (code < -512) code = -512;
        }
        /* GM6020 ID 6 occupies bytes 2/3 in command group 0x1FF. */
        data[2] = (uint8_t)(((uint16_t)code) >> 8);
        data[3] = (uint8_t)code;
        uint32_t mailbox;
        if (HAL_CAN_AddTxMessage(&hcan2, &tx, data, &mailbox) == HAL_OK)
          diag_can2_tx_ok_count++;
        else
          diag_can2_tx_fail_count++;
        last_tx_ms = now;
      }
    }
    HAL_Delay(1);
  }
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
#ifdef MINIMAL_CAN2_DIAG
  return MinimalCan2DiagMain();
#endif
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_SPI1_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART3_UART_Init();
  MX_RNG_Init();
  MX_RTC_Init();
  MX_TIM1_Init();
  MX_TIM10_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM8_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_SPI2_Init();
  MX_CRC_Init();
  MX_DAC_Init();
  /* USER CODE BEGIN 2 */
	/* The upper-computer link must not depend on any IMU/CAN/application
	 * initialization.  Bring CDC up first so a transient peripheral failure
	 * cannot make the board disappear from USB. */
	MX_USB_DEVICE_Init();
	RobotInit(); // 唯一的初始化函数
  LOGINFO("[main] SystemInit() and RobotInit() done");
  /* USER CODE END 2 */

  /* Call init function for freertos objects (in freertos.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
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

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
