#pragma once
#include <stdint.h>
#ifndef __GNUC__
#define __attribute__(x)
#endif
typedef struct {uint32_t ODR;} GPIO_TypeDef;
typedef struct {uint32_t DOR1;} DAC_TypeDef;
typedef struct {uint32_t CYCCNT;} DWT_Type;
extern GPIO_TypeDef test_gpio;
extern DAC_TypeDef test_dac;
extern DWT_Type test_dwt;
#define DAC1 (&test_dac)
#define DWT (&test_dwt)
#define GPIO_SWEN_GPIO_Port (&test_gpio)
#define GPIO_DIR_GPIO_Port (&test_gpio)
#define GPIO_SWEN_Pin 1u
#define GPIO_DIR_Pin 2u
extern uint32_t SystemCoreClock;
static inline uint32_t __get_PRIMASK(void) {return 0;}
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
uint32_t HAL_GetTick(void);
