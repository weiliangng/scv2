/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : app_freertos.c
 * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_diagnostics.h"
#include "app_watchdog.h"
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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize);

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize)
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
  /* Called from PendSV on this port's MSP, not the overflowing task's PSP.
   * Never print, allocate, block, call RTOS APIs or dereference the task/name:
   * its TCB/name may already have been corrupted. */
  (void)task_name;
  __disable_irq();
  GPIO_SWEN_GPIO_Port->BSRR = (uint32_t)GPIO_SWEN_Pin << 16u;
  g_app_watchdog_failed = 1u;
  IWDG->KR = 0xccccu;

  extern StaticTask_t defaultTaskControlBlock, usbCDCTxTaskControlBlock;
  extern StaticTask_t telemetryTaskControlBlock, myTask04ControlBlock;
  extern StaticTask_t myTask05ControlBlock, myTask06ControlBlock;
  uint32_t mask = 0u;
  if (task == (TaskHandle_t)&defaultTaskControlBlock)
    mask = 1u;
  else if (task == (TaskHandle_t)&usbCDCTxTaskControlBlock)
    mask = 2u;
  else if (task == (TaskHandle_t)&telemetryTaskControlBlock)
    mask = 4u;
  else if (task == (TaskHandle_t)&myTask04ControlBlock)
    mask = 8u;
  else if (task == (TaskHandle_t)&myTask05ControlBlock)
    mask = 16u;
  else if (task == (TaskHandle_t)&myTask06ControlBlock)
    mask = 32u;
  else if (task == (TaskHandle_t)&xIdleTaskTCBBuffer)
    mask = 64u;
  AppDiagnostics_RecordStackOverflow(mask);
  /* No flash here: the independent watchdog resets, and early boot journals
   * the retained report with SWEN low before the existing shutdown latch. */
  for (;;)
  {
  }
}

/* USER CODE END Application */
