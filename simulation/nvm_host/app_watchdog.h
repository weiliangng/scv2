#pragma once
#include <stdint.h>
extern volatile uint8_t g_app_watchdog_failed;
#define APP_WATCHDOG_TASK_CONTROL 1
void AppWatchdog_Heartbeat(int task);
void AppWatchdog_FlashFailed(void);
