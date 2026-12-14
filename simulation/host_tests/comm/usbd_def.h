#pragma once
#include <stdint.h>
#include <stddef.h>

typedef struct
{
  uint32_t dev_state;
  void *pClassData;
} USBD_HandleTypeDef;

#define USBD_STATE_CONFIGURED 4u
#define USBD_OK 0u
#define USBD_BUSY 1u
#define USBD_FAIL 2u

#define UNUSED(x) ((void)(x))
