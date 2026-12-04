#pragma once

#include <stdint.h>

enum {
 TRACE_CONTROL,
 TRACE_IMU_I2C,
 TRACE_AUX_I2C,
 TRACE_TELEMETRY,
 TRACE_USB_UART,
 TRACE_BLUETOOTH_UART
};

#ifdef BENCH_SYSTEMVIEW
#include "SEGGER_SYSVIEW.h"
void systemview_poll(uint32_t now);
#define TRACE_BEGIN(marker) SEGGER_SYSVIEW_MarkStart(marker)
#define TRACE_END(marker) SEGGER_SYSVIEW_MarkStop(marker)
#define TRACE_IRQ_BEGIN() SEGGER_SYSVIEW_RecordEnterISR()
#define TRACE_IRQ_END() SEGGER_SYSVIEW_RecordExitISR()
#else
#define TRACE_BEGIN(marker) ((void)0)
#define TRACE_END(marker) ((void)0)
#define TRACE_IRQ_BEGIN() ((void)0)
#define TRACE_IRQ_END() ((void)0)
#endif
