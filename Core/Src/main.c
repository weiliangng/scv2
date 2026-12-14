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
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>

#include "task_dbg_over_usb.h"
#include "usb_cli.h"
#include "app_constants.h"
#include "can_protocol.h"
#include "capacitor_monitor.h"
#include "command_inputs.h"
#include "shared_state.h"
#include "telemetry_uart.h"
#include "telemetry_slow_adc_task.h"
#include "telemetry_task.h"
#include "referee_uart.h"
#include "nvm_eeprom.h"
#include "stm32g4xx_ll_dac.h"
#include "scap_io_owner.h"
#include "scap_adaptive.h"
#include "scap_readonly_telemetry.h"
#include "scap_text_writer.h"
#include "app_watchdog.h"
#include "app_diagnostics.h"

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
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;
DMA_HandleTypeDef hdma_adc2;

COMP_HandleTypeDef hcomp4;

DAC_HandleTypeDef hdac1;
DAC_HandleTypeDef hdac3;

FDCAN_HandleTypeDef hfdcan1;

IWDG_HandleTypeDef hiwdg;

OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;
OPAMP_HandleTypeDef hopamp3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart3_rx;

osThreadId defaultTaskHandle;
uint32_t defaultTaskBuffer[ 128 ];
osStaticThreadDef_t defaultTaskControlBlock;
osThreadId telemetryTaskHandle;
uint32_t telemetryTaskBuffer[ 672 ];
osStaticThreadDef_t telemetryTaskControlBlock;
osThreadId slowAdcTaskHandle;
uint32_t myTask04Buffer[ SCAP_SLOW_TASK_STACK_WORDS ];
osStaticThreadDef_t myTask04ControlBlock;
osThreadId cliTaskHandle;
uint32_t myTask05Buffer[ 1536 ];
osStaticThreadDef_t myTask05ControlBlock;
osThreadId uartParsingTaskHandle;
uint32_t myTask06Buffer[ 256 ];
osStaticThreadDef_t myTask06ControlBlock;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_DAC1_Init(void);
static void MX_DAC3_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_OPAMP3_Init(void);
static void MX_COMP4_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_IWDG_Init(void);
void StartDefaultTask(void const * argument);
void StartTelemetryTask(void const * argument);
void StartSlowAdcTask(void const * argument);
void StartCliTask(void const * argument);
void StartUartParsingTask(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void CycleCountWatchdog_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void AppDac3_InitDefaults(void)
{
  (void)HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, DAC3_CH1_BOOT_U12);
  (void)HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_2, DAC_ALIGN_12B_R, DAC3_CH2_BOOT_U12);
  (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 2500u);
  (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, 2500u);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  const bool was_iwdg_reset = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET);
  AppDiagnostics_CaptureReset(RCC->CSR, was_iwdg_reset ? 1u : 0u);
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* Automatic crash persistence precedes the watchdog latch and every control
   * peripheral. This path cannot resume switching after a watchdog failure. */
  AppDiagnostics_BootJournal();
  if (was_iwdg_reset){while (1){}}//hang forever
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  (void)NvmEeprom_Init();
  AppConstants_InitFromNvm();

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_DAC1_Init();
  MX_DAC3_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_COMP4_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  AppWatchdog_Init(&hiwdg);
  CapacitorMonitor_Init();
  ScapIo_Init();
  CycleCountWatchdog_Init();
  DbgUsb_Init();
  TelemetryUart_Init(&huart1);
  UsbCli_Init();
#if USE_HAL_FDCAN_REGISTER_CALLBACKS == 1
  if (HAL_FDCAN_RegisterRxFifo0Callback(&hfdcan1, HAL_FDCAN_RxFifo0Callback) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  if (HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_RX_FIFO0, FDCAN_INTERRUPT_LINE0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_PROTOCOL_ERROR, FDCAN_INTERRUPT_LINE0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_SMSG, FDCAN_INTERRUPT_LINE0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                      FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_TX_COMPLETE,
                                      FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DAC_Start(&hdac3, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DAC_Start(&hdac3, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  AppDac3_InitDefaults();
  if (HAL_OPAMP_Start(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_OPAMP_Start(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_OPAMP_Start(&hopamp3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_COMP_Start(&hcomp4) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_DIFFERENTIAL_ENDED) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)g_adc2_dma_buf, 3) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_DMA_DISABLE_IT(&hdma_adc2, DMA_IT_TC | DMA_IT_HT);
  HAL_NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel2_IRQn);

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc1_dma_buf, 2) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT);

  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }


  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadStaticDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128, defaultTaskBuffer, &defaultTaskControlBlock);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of telemetryTask */
  osThreadStaticDef(telemetryTask, StartTelemetryTask, osPriorityNormal, 0, sizeof(telemetryTaskBuffer)/sizeof(telemetryTaskBuffer[0]), telemetryTaskBuffer, &telemetryTaskControlBlock);
  telemetryTaskHandle = osThreadCreate(osThread(telemetryTask), NULL);

  /* definition and creation of slowAdcTask */
  /* The periodic controller must not wait behind telemetry formatting or CLI work. */
  osThreadStaticDef(slowAdcTask, StartSlowAdcTask, osPriorityAboveNormal, 0, SCAP_SLOW_TASK_STACK_WORDS, myTask04Buffer, &myTask04ControlBlock);
  slowAdcTaskHandle = osThreadCreate(osThread(slowAdcTask), NULL);

  /* definition and creation of cliTask */
  osThreadStaticDef(cliTask, StartCliTask, osPriorityLow, 0, 1536, myTask05Buffer, &myTask05ControlBlock);
  cliTaskHandle = osThreadCreate(osThread(cliTask), NULL);

  /* definition and creation of uartParsingTask */
  osThreadStaticDef(uartParsingTask, StartUartParsingTask, osPriorityNormal, 0, 256, myTask06Buffer, &myTask06ControlBlock);
  uartParsingTaskHandle = osThreadCreate(osThread(uartParsingTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  AppWatchdog_RefreshBeforeScheduler();
  /* USER CODE END RTOS_THREADS */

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV3;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 3;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_6CYCLES_5;
  sConfig.SingleDiff = ADC_DIFFERENTIAL_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VOPAMP2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VOPAMP3_ADC2;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief COMP4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_COMP4_Init(void)
{

  /* USER CODE BEGIN COMP4_Init 0 */

  /* USER CODE END COMP4_Init 0 */

  /* USER CODE BEGIN COMP4_Init 1 */

  /* USER CODE END COMP4_Init 1 */
  hcomp4.Instance = COMP4;
  hcomp4.Init.InputPlus = COMP_INPUT_PLUS_IO1;
  hcomp4.Init.InputMinus = COMP_INPUT_MINUS_DAC3_CH2;
  hcomp4.Init.OutputPol = COMP_OUTPUTPOL_NONINVERTED;
  hcomp4.Init.Hysteresis = COMP_HYSTERESIS_NONE;
  hcomp4.Init.BlankingSrce = COMP_BLANKINGSRC_NONE;
  hcomp4.Init.TriggerMode = COMP_TRIGGERMODE_NONE;
  if (HAL_COMP_Init(&hcomp4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN COMP4_Init 2 */

  /* USER CODE END COMP4_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_BOTH;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief DAC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC3_Init(void)
{

  /* USER CODE BEGIN DAC3_Init 0 */

  /* USER CODE END DAC3_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC3_Init 1 */

  /* USER CODE END DAC3_Init 1 */

  /** DAC Initialization
  */
  hdac3.Instance = DAC3;
  if (HAL_DAC_Init(&hdac3) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_INTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac3, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  if (HAL_DAC_ConfigChannel(&hdac3, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC3_Init 2 */

  /* USER CODE END DAC3_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 6;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 13;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */
  /*
   * Accept only SUPERCAP_NODE_ID; reject everything else.
   * Must be called before HAL_FDCAN_Start().
   */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                  FDCAN_ACCEPT_IN_RX_FIFO1, /* NonMatchingStd */
                                  FDCAN_ACCEPT_IN_RX_FIFO1, /* NonMatchingExt */
                                  FDCAN_REJECT_REMOTE,  /* RejectRemoteStd */
                                  FDCAN_REJECT_REMOTE   /* RejectRemoteExt */
                                  ) != HAL_OK)
  {
    Error_Handler();
  }

  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID2 = 0x7FF; /* exact match mask for 11-bit IDs */

  filter.FilterIndex = 0;
  filter.FilterID1 = SUPERCAP_NODE_ID;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_4;
  hiwdg.Init.Window = 4095;
  hiwdg.Init.Reload = 399;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief OPAMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP1_Init(void)
{

  /* USER CODE BEGIN OPAMP1_Init 0 */

  /* USER CODE END OPAMP1_Init 0 */

  /* USER CODE BEGIN OPAMP1_Init 1 */

  /* USER CODE END OPAMP1_Init 1 */
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp1.Init.Mode = OPAMP_FOLLOWER_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_DAC;
  hopamp1.Init.InternalOutput = DISABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP1_Init 2 */

  /* USER CODE END OPAMP1_Init 2 */

}

/**
  * @brief OPAMP2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP2_Init(void)
{

  /* USER CODE BEGIN OPAMP2_Init 0 */

  /* USER CODE END OPAMP2_Init 0 */

  /* USER CODE BEGIN OPAMP2_Init 1 */

  /* USER CODE END OPAMP2_Init 1 */
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp2.Init.Mode = OPAMP_PGA_MODE;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO1;
  hopamp2.Init.InternalOutput = ENABLE;
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp2.Init.PgaGain = OPAMP_PGA_GAIN_2_OR_MINUS_1;
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP2_Init 2 */

  /* USER CODE END OPAMP2_Init 2 */

}

/**
  * @brief OPAMP3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP3_Init(void)
{

  /* USER CODE BEGIN OPAMP3_Init 0 */

  /* USER CODE END OPAMP3_Init 0 */

  /* USER CODE BEGIN OPAMP3_Init 1 */

  /* USER CODE END OPAMP3_Init 1 */
  hopamp3.Instance = OPAMP3;
  hopamp3.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp3.Init.Mode = OPAMP_PGA_MODE;
  hopamp3.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO1;
  hopamp3.Init.InternalOutput = ENABLE;
  hopamp3.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp3.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp3.Init.PgaGain = OPAMP_PGA_GAIN_2_OR_MINUS_1;
  hopamp3.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP3_Init 2 */

  /* USER CODE END OPAMP3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3839; /* 96 MHz / 3840 = 25 kHz. */
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC2REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_2);
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  huart1.Init.BaudRate = 921600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_DIR_Pin|GPIO_RVSOFF_Pin|GPIO_MODELSB_Pin|GPIO_NSIL_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_LED_GPIO_Port, GPIO_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_SWEN_Pin|GPIO_MODEMSB_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC14 PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PG10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PA3 PA8 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_8|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_DIR_Pin */
  GPIO_InitStruct.Pin = GPIO_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIO_DIR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB2 PB12 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_12|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_LED_Pin */
  GPIO_InitStruct.Pin = GPIO_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_RVSOFF_Pin */
  GPIO_InitStruct.Pin = GPIO_RVSOFF_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_RVSOFF_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : GPIO_SWEN_Pin GPIO_MODEMSB_Pin GPIO_MODELSB_Pin GPIO_NSIL_Pin */
  GPIO_InitStruct.Pin = GPIO_SWEN_Pin|GPIO_MODEMSB_Pin|GPIO_MODELSB_Pin|GPIO_NSIL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_Device */
  MX_USB_Device_Init();
  /* USER CODE BEGIN 5 */
  AppWatchdog_SupervisorRun(argument);
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTelemetryTask */
/**
* @brief Function implementing the telemetryTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTelemetryTask */
static telemetry_task_diagnostics_t s_telemetry_diagnostics;
/* Reused once per second. Keep the existing telemetry task stack bounded. */
static char s_readonly_record[288];

static uint16_t format_readonly_record(uint32_t now_ms)
{
  static scap_adaptive_evidence_t evidence; /* telemetry producer owns this scratch */
  const uint32_t uid[3] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
  ScapAdaptive_ReadEvidenceSummary(&evidence);
  return (uint16_t)ScapReadonly_Format(s_readonly_record, sizeof(s_readonly_record),
      &evidence, now_ms, AppDiagnostics_BuildTag(), uid, AppDiagnostics_ResetFlags());
}

void TelemetryTask_ReadDiagnostics(telemetry_task_diagnostics_t *out)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = s_telemetry_diagnostics;
  if (!primask)
    __enable_irq();
}

void StartTelemetryTask(void const * argument)
{
  /* USER CODE BEGIN StartTelemetryTask */
  (void)argument;
  /* Infinite loop */
  static uint32_t hello_seq = 0U;
  static uint32_t last_adc_rate_ms = 0U;
  static uint32_t last_adc_seq_count = 0U;
  static uint32_t adc_seq_hz = 0U;
  static uint32_t last_readonly_ms;
  static bool readonly_sent;
  char msg[640];
  uint32_t next_wake_tick = osKernelSysTick();
  DbgUsb_AttachTask();
  const uint32_t period_ticks = pdMS_TO_TICKS(TELEMETRY_TASK_PERIOD_MS);
  _Static_assert(pdMS_TO_TICKS(TELEMETRY_TASK_PERIOD_MS) > 0u, "Telemetry needs a nonzero tick period");
  for(;;)
  {
    DbgUsb_Service();
    const uint32_t tick = osKernelSysTick();
    if ((int32_t)(tick - next_wake_tick) < 0) {
      DbgUsb_Wait(next_wake_tick - tick);
      continue;
    }
    const uint32_t work_start_cycles = DWT->CYCCNT;
    const uint32_t now_ms = HAL_GetTick();
    if (last_adc_rate_ms == 0U)
    {
      last_adc_rate_ms = now_ms;
      last_adc_seq_count = g_adc_seq_count;
    }
    else
    {
      const uint32_t dt_ms = (uint32_t)(now_ms - last_adc_rate_ms);
      if (dt_ms >= 1000U)
      {
        const uint32_t seq_count_now = g_adc_seq_count;
        const uint32_t dseq = (uint32_t)(seq_count_now - last_adc_seq_count);
        if (dt_ms != 0U)
        {
          adc_seq_hz = (uint32_t)((dseq * 1000U + (dt_ms / 2U)) / dt_ms);
        }
        last_adc_rate_ms = now_ms;
        last_adc_seq_count = seq_count_now;
      }
    }
    g_adc_seq_hz = adc_seq_hz;
    g_telemetry_seq = hello_seq;

    /* T1 is a diagnostic snapshot. Values are deliberately sampled from the
     * existing DMA/register/shared-state snapshots without changing control. */
    const uint16_t adc_vcap = g_adc1_dma_buf[0] & 0x0FFFu;
    const uint16_t adc_vbus = g_adc1_dma_buf[1] & 0x0FFFu;
    const uint16_t adc_iload = g_adc2_dma_buf[0] & 0x0FFFu;
    const uint16_t adc_iop = g_adc2_dma_buf[1] & 0x0FFFu;
    const uint16_t adc_ion = g_adc2_dma_buf[2] & 0x0FFFu;
    const float v_bus = g_latest.v_bus;
    const float v_cap = g_latest.v_cap;
    const float i_load = g_latest.i_load;
    const float i_out_p = g_latest.i_out_p;
    const float i_out_n = g_latest.i_out_n;
    const float i_out = g_latest.i_out;
    const float i_conv = g_latest.i_conv;
    const int32_t cap_energy_mj = g_cap_energy_mj;
    can_command_state_t can_command;
    uart_command_state_t uart_command;
    manual_command_state_t manual_command;
    pushbutton_command_state_t pushbutton_command;
    control_status_t control_status;
    capacitor_monitor_status_t cap_monitor_status;
    CanProtocol_ReadCommandSnapshot(&can_command);
    CommandInputs_ReadUartSnapshot(&uart_command);
    CommandInputs_ReadManualSnapshot(&manual_command);
    CommandInputs_ReadPushbuttonSnapshot(&pushbutton_command);
    ScapIo_ReadStatus(&control_status);
    CapacitorMonitor_ReadStatus(&cap_monitor_status);
    DbgUsbStats dbg_stats;
    DbgUsb_GetStats(&dbg_stats);
    const uint32_t can_tx_enqueue_failures = TelemetrySlowAdcTask_GetCanTxEnqueueFailureCount();

    const uint32_t can_valid = can_command.can_cmd_timestamp != 0u ? 1u : 0u;
    const uint32_t can_bus_up = CanProtocol_IsBusActive(now_ms) ? 1u : 0u;
    const uint32_t uart_swen_req = (control_status.uart_power_fresh &&
                                    control_status.uart_energy_fresh) ? 1u : 0u;
    const int32_t v_bus_mV = (int32_t)(v_bus * 1000.0f);
    const int32_t v_cap_mV = (int32_t)(v_cap * 1000.0f);
    const int32_t i_load_mA = (int32_t)(i_load * 1000.0f);
    const int32_t i_out_p_mA = (int32_t)(i_out_p * 1000.0f);
    const int32_t i_out_n_mA = (int32_t)(i_out_n * 1000.0f);
    const int32_t i_out_mA = (int32_t)(i_out * 1000.0f);
    const int32_t i_conv_mA = (int32_t)(i_conv * 1000.0f);
    const int32_t pset_w = (int32_t)g_latest.p_set;
    const int32_t vcap_max_mV = (int32_t)(cap_monitor_status.vcap_max_v * 1000.0f + 0.5f);
    const uint32_t swen_out = HAL_GPIO_ReadPin(GPIOB, GPIO_SWEN_Pin) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t dir_out = HAL_GPIO_ReadPin(GPIOB, GPIO_DIR_Pin) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t mode_out =
        (HAL_GPIO_ReadPin(GPIOB, GPIO_MODEMSB_Pin) != GPIO_PIN_RESET ? 2u : 0u) |
        (HAL_GPIO_ReadPin(GPIOB, GPIO_MODELSB_Pin) != GPIO_PIN_RESET ? 1u : 0u);
    const uint32_t rvsoff_out = HAL_GPIO_ReadPin(GPIOB, GPIO_RVSOFF_Pin) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t nsil_out = HAL_GPIO_ReadPin(GPIOB, GPIO_NSIL_Pin) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t led_out = HAL_GPIO_ReadPin(GPIO_LED_GPIO_Port, GPIO_LED_Pin) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t btn_in = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != GPIO_PIN_RESET ? 1u : 0u;
    const uint32_t dac1_ch1 = HAL_DAC_GetValue(&hdac1, DAC_CHANNEL_1) & 0x0FFFu;
    const uint32_t dac1_ch2 = HAL_DAC_GetValue(&hdac1, DAC_CHANNEL_2) & 0x0FFFu;
    const uint32_t dac3_ch1 = HAL_DAC_GetValue(&hdac3, DAC_CHANNEL_1) & 0x0FFFu;
    const uint32_t dac3_ch2 = HAL_DAC_GetValue(&hdac3, DAC_CHANNEL_2) & 0x0FFFu;
    scap_adaptive_status_t st;ScapAdaptive_ReadStatus(&st);
    scap_text_writer_t record;
    ScapText_Begin(&record,msg,sizeof(msg),"T2");
    ScapText_U32(&record,(uint32_t)((unsigned long)hello_seq++));
    ScapText_U32(&record,(uint32_t)((unsigned long)adc_seq_hz));
    ScapText_U32(&record,(uint32_t)((unsigned long)dbg_stats.telemetry_records_dropped));
    ScapText_U32(&record,(uint32_t)((unsigned long)g_dma1_ch1_irq_cycles_last));
    ScapText_U32(&record,(uint32_t)((unsigned long)g_dma1_ch1_irq_cycles_max));
    ScapText_U32(&record,(uint32_t)((unsigned)adc_vcap));
    ScapText_U32(&record,(uint32_t)((unsigned)adc_vbus));
    ScapText_U32(&record,(uint32_t)((unsigned)adc_iload));
    ScapText_U32(&record,(uint32_t)((unsigned)adc_iop));
    ScapText_U32(&record,(uint32_t)((unsigned)adc_ion));
    ScapText_I32(&record,(int32_t)((long)v_cap_mV));
    ScapText_I32(&record,(int32_t)((long)v_bus_mV));
    ScapText_I32(&record,(int32_t)((long)i_load_mA));
    ScapText_I32(&record,(int32_t)((long)i_out_p_mA));
    ScapText_I32(&record,(int32_t)((long)i_out_n_mA));
    ScapText_I32(&record,(int32_t)((long)i_out_mA));
    ScapText_I32(&record,(int32_t)((long)i_conv_mA));
    ScapText_I32(&record,(int32_t)((long)pset_w));
    ScapText_U32(&record,(uint32_t)((unsigned long)btn_in));
    ScapText_U32(&record,(uint32_t)((unsigned long)dir_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)swen_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)mode_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)rvsoff_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)nsil_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)led_out));
    ScapText_U32(&record,(uint32_t)((unsigned long)dac1_ch1));
    ScapText_U32(&record,(uint32_t)((unsigned long)dac1_ch2));
    ScapText_U32(&record,(uint32_t)((unsigned long)dac3_ch1));
    ScapText_U32(&record,(uint32_t)((unsigned long)dac3_ch2));
    ScapText_U32(&record,(uint32_t)((unsigned)control_status.mode_request));
    ScapText_U32(&record,(uint32_t)((unsigned)control_status.decision));
    ScapText_U32(&record,(uint32_t)(control_status.swen_request ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(g_is_safe ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(control_status.uvlo_lockout ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(control_status.fault_latched ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)control_status.fault_bits));
    ScapText_U32(&record,(uint32_t)((unsigned)control_status.fault_healthy_ms));
    ScapText_U32(&record,(uint32_t)((unsigned long)can_bus_up));
    ScapText_U32(&record,(uint32_t)((unsigned)can_command.can_power));
    ScapText_U32(&record,(uint32_t)((unsigned)can_valid));
    ScapText_U32(&record,(uint32_t)(control_status.can_fresh ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)can_command.can_energy));
    ScapText_U32(&record,(uint32_t)((can_valid != 0u && !can_command.can_energy_disabled) ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(control_status.can_fresh ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(can_command.can_energy_disabled ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(can_command.can_swen ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)can_valid));
    ScapText_U32(&record,(uint32_t)(control_status.can_fresh ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)uart_command.power_w.value));
    ScapText_U32(&record,(uint32_t)(uart_command.power_w.present ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(control_status.uart_power_fresh ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)uart_command.energy_j.value));
    ScapText_U32(&record,(uint32_t)(uart_command.energy_j.present ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(control_status.uart_energy_fresh ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)uart_swen_req));
    ScapText_I32(&record,(int32_t)((int)manual_command.power_w.value));
    ScapText_U32(&record,(uint32_t)(manual_command.power_w.present ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(manual_command.swen.value ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(manual_command.swen.present ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(pushbutton_command.swen.value ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)(pushbutton_command.swen.present ? 1u : 0u));
    ScapText_I32(&record,(int32_t)((long)cap_energy_mj));
    ScapText_I32(&record,(int32_t)((long)vcap_max_mV));
    ScapText_U32(&record,(uint32_t)(cap_monitor_status.unhealthy_latched ? 1u : 0u));
    ScapText_U32(&record,(uint32_t)((unsigned)cap_monitor_status.bad_window_count));
    ScapText_U32(&record,(uint32_t)((unsigned)cap_monitor_status.derate_count));
    ScapText_I32(&record,(int32_t)((long)cap_monitor_status.last_energy_gain_mj));
    ScapText_I32(&record,(int32_t)((long)cap_monitor_status.last_vcap_gain_mv));
    ScapText_U32(&record,(uint32_t)((unsigned long)can_tx_enqueue_failures));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.algorithm)));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.feedback)));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.budget*1000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.pi_trim*1000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.pi_z*1000.0f))));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.flags)));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.map_version)));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.checkpoint_generation)));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.theta[0]*1000000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.theta[1]*1000000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.theta[2]*1000000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.theta[3]*1000000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.coefficients[0]*1000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.coefficients[1]*1000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.coefficients[2]*1000.0f))));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.coefficients[3]*1000.0f))));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.windows[0])));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.windows[1])));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.accepted)));
    ScapText_U32(&record,(uint32_t)((unsigned long)(st.rejected)));
    ScapText_I32(&record,(int32_t)((long)((int32_t)(st.sigma*1000.0f))));
    ScapText_U32(&record,(uint32_t)((unsigned long)((CanProtocol_IsLinkHealthy(now_ms)?1u:0u))));
    ScapText_U32(&record,(uint32_t)((unsigned long)((can_valid ? (uint32_t)(now_ms-can_command.can_cmd_timestamp) : UINT32_MAX))));
    ScapText_U32(&record,(uint32_t)((unsigned long)(now_ms)));
    int len = (int)ScapText_End(&record);
    if (len > 0 && (size_t)len < sizeof(msg))
    {
      size_t msg_len = (size_t)len;
      if (msg_len >= sizeof(msg))
      {
        msg[sizeof(msg) - 3U] = '\r';
        msg[sizeof(msg) - 2U] = '\n';
        msg[sizeof(msg) - 1U] = '\0';
        msg_len = sizeof(msg) - 1U;
      }
      uint16_t extra_len = 0u;
      if (!readonly_sent || (uint32_t)(now_ms - last_readonly_ms) >= 1000u)
      {
        extra_len = format_readonly_record(now_ms);
        last_readonly_ms = now_ms;
        readonly_sent = true;
      }
      (void)TelemetryUart_TryWritePair((const uint8_t *)msg, (uint16_t)msg_len,
                                      (const uint8_t *)s_readonly_record, extra_len);
      if (g_usb_telemetry_enabled)
      {
        (void)dbg_try_write((const uint8_t *)msg, (uint16_t)msg_len);
        if (extra_len)
          (void)dbg_try_write((const uint8_t *)s_readonly_record, extra_len);
      }
    }
    AppWatchdog_Heartbeat(APP_WATCHDOG_TASK_TELEMETRY);
    const uint32_t work_cycles = DWT->CYCCNT - work_start_cycles;
    s_telemetry_diagnostics.work_cycles_last = work_cycles;
    if (work_cycles > s_telemetry_diagnostics.work_cycles_max)
      s_telemetry_diagnostics.work_cycles_max = work_cycles;
    s_telemetry_diagnostics.iterations++;
    /* Service USB wakeups between snapshots; skip overdue telemetry deadlines. */
    const uint32_t elapsed_ticks = osKernelSysTick() - next_wake_tick;
    const uint32_t skipped = elapsed_ticks / period_ticks;
    s_telemetry_diagnostics.skipped_periods += skipped;
    next_wake_tick += (skipped + 1u) * period_ticks;
  }
  /* USER CODE END StartTelemetryTask */
}

/* USER CODE BEGIN Header_StartSlowAdcTask */
/**
* @brief Function implementing the slowAdcTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSlowAdcTask */
void StartSlowAdcTask(void const * argument)
{
  /* USER CODE BEGIN StartSlowAdcTask */
  TelemetrySlowAdcTask_Run(argument);

  for (;;)
  {
    osDelay(1000);
  }
  /* USER CODE END StartSlowAdcTask */
}

/* USER CODE BEGIN Header_StartCliTask */
/**
* @brief Function implementing the cliTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCliTask */
void StartCliTask(void const * argument)
{
  /* USER CODE BEGIN StartCliTask */
  UsbCli_Task(argument);
  /* USER CODE END StartCliTask */
}

/* USER CODE BEGIN Header_StartUartParsingTask */
/**
* @brief Function implementing the uartParsingTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartParsingTask */
void StartUartParsingTask(void const * argument)
{
  /* USER CODE BEGIN StartUartParsingTask */
  (void)argument;
  RefereeUart_Task(&huart3);
  /* USER CODE END StartUartParsingTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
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
