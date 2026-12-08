#pragma once
#include <stdint.h>
#define __attribute__(x)
#define __DMB() ((void)0)
#define __DSB() ((void)0)
extern uint32_t g_host_irq_disabled;
#define __disable_irq() (g_host_irq_disabled = 1u)
typedef struct { uint32_t BSRR, ODR; } host_gpio_t;
typedef struct { uint32_t CFSR, HFSR; } host_scb_t;
typedef struct { uint32_t KR; } host_iwdg_t;
extern host_gpio_t g_host_gpio;
extern host_scb_t g_host_scb;
extern host_iwdg_t g_host_iwdg;
extern uint32_t SystemCoreClock;
#define GPIO_SWEN_GPIO_Port (&g_host_gpio)
#define GPIO_SWEN_Pin 16u
#define SCB (&g_host_scb)
#define IWDG (&g_host_iwdg)
uint32_t HAL_GetTick(void);
