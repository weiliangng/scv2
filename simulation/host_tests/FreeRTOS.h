#pragma once
#include <stdint.h>
/* Only types needed by app_freertos.c and the actual vendor stack macro. */
#define configCHECK_FOR_STACK_OVERFLOW 2
#define portSTACK_GROWTH (-1)
#define configMINIMAL_STACK_SIZE 128u
typedef uint32_t StackType_t;
typedef struct { StackType_t *pxStack; char *pcTaskName; } StaticTask_t;
typedef StaticTask_t *TaskHandle_t;
