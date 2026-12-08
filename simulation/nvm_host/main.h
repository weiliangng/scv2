#pragma once
#include <stdint.h>
typedef struct { uint32_t ODR; } host_gpio_t;
typedef struct { uint32_t CYCCNT; } host_dwt_t;
extern host_gpio_t host_gpio;
extern host_dwt_t host_dwt;
extern uint32_t SystemCoreClock, host_ipsr, host_primask;
#define GPIO_SWEN_GPIO_Port (&host_gpio)
#define GPIO_SWEN_Pin 16u
#define DWT (&host_dwt)
#define __get_IPSR() host_ipsr
#define __get_PRIMASK() host_primask
#define __disable_irq() (host_primask = 1u)
#define __enable_irq() (host_primask = 0u)
