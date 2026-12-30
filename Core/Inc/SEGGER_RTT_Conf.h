#ifndef SCV2_SEGGER_RTT_CONF_H
#define SCV2_SEGGER_RTT_CONF_H

#define RTT_USE_ASM 0
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS 2
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS 1
#define BUFFER_SIZE_UP 128
#define BUFFER_SIZE_DOWN 64
/* Target builds use SEGGER's Cortex-M locks for initialization. The single
 * telemetry producer uses NoLock writes so the 50 kHz ISR is never masked. */
#if !defined(__arm__) && !defined(__thumb__)
#define SEGGER_RTT_LOCK() do {} while (0)
#define SEGGER_RTT_UNLOCK() do {} while (0)
#endif
#endif
