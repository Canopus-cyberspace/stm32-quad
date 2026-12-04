#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT.h"
#include "trace.h"

extern const SEGGER_SYSVIEW_OS_API SYSVIEW_X_OS_TraceAPI;

enum { TRACE_READY = 0, TRACE_RECORDING = 1, TRACE_COMPLETE = 2 };

/* Read by capture-systemview.ps1 through the board's SWD probe. */
volatile struct {
 uint32_t magic, request_ms, state, buffer, capacity, bytes;
} systemview_capture;

static void describe_system(void) {
 SEGGER_SYSVIEW_SendSysDesc("N=F401RE Bench,D=STM32F401RE,O=FreeRTOS");
 SEGGER_SYSVIEW_SendSysDesc("I#15=SysTick");
 SEGGER_SYSVIEW_SendSysDesc("I#33=USART2 TX DMA");
 SEGGER_SYSVIEW_SendSysDesc("I#44=TIM2 RX");
 SEGGER_SYSVIEW_SendSysDesc("I#46=TIM4 RX");
 SEGGER_SYSVIEW_SendSysDesc("I#53=USART1 RX");
 SEGGER_SYSVIEW_SendSysDesc("I#54=USART2 RX");
 SEGGER_SYSVIEW_SendSysDesc("I#86=USART1 TX DMA");
#ifdef Q2_CH3_EXTI
 SEGGER_SYSVIEW_SendSysDesc("I#56=EXTI CH3 RX");
#endif
 SEGGER_SYSVIEW_NameMarker(TRACE_CONTROL, "Control cycle");
 SEGGER_SYSVIEW_NameMarker(TRACE_IMU_I2C, "MPU6050 I2C");
 SEGGER_SYSVIEW_NameMarker(TRACE_AUX_I2C, "Compass/barometer I2C");
 SEGGER_SYSVIEW_NameMarker(TRACE_TELEMETRY, "Telemetry frame");
 SEGGER_SYSVIEW_NameMarker(TRACE_USB_UART, "USB UART enqueue");
 SEGGER_SYSVIEW_NameMarker(TRACE_BLUETOOTH_UART, "Bluetooth UART enqueue");
}

void SEGGER_SYSVIEW_Conf(void) {
 SEGGER_SYSVIEW_Init(configCPU_CLOCK_HZ, configCPU_CLOCK_HZ, &SYSVIEW_X_OS_TraceAPI, describe_system);
 SEGGER_SYSVIEW_SetRAMBase(0x20000000u);
 const SEGGER_RTT_BUFFER_UP *channel = &_SEGGER_RTT.aUp[SEGGER_SYSVIEW_GetChannelID()];
 systemview_capture.buffer = (uint32_t)(uintptr_t)channel->pBuffer;
 systemview_capture.capacity = channel->SizeOfBuffer;
 systemview_capture.state = TRACE_READY;
 systemview_capture.magic = 0x53564431u;
}

void systemview_poll(uint32_t now) {
 static uint32_t deadline;
 const unsigned index = (unsigned)SEGGER_SYSVIEW_GetChannelID();
 SEGGER_RTT_BUFFER_UP *channel = &_SEGGER_RTT.aUp[index];
 if (systemview_capture.state == TRACE_RECORDING) {
  if ((int32_t)(now - deadline) < 0 && SEGGER_RTT_GetAvailWriteSpace(index) > 1024u) {
   return;
  }
  taskENTER_CRITICAL();
  SEGGER_SYSVIEW_Stop();
  systemview_capture.bytes = channel->WrOff;
  systemview_capture.state = TRACE_COMPLETE;
  taskEXIT_CRITICAL();
  return;
 }

 const uint32_t duration = systemview_capture.request_ms;
 if (!duration) {
  return;
 }
 systemview_capture.request_ms = 0;
 if (duration < 100u || duration > 1000u) {
  return;
 }
 taskENTER_CRITICAL();
 channel->RdOff = 0;
 channel->WrOff = 0;
 deadline = now + pdMS_TO_TICKS(duration);
 systemview_capture.bytes = 0;
 systemview_capture.state = TRACE_RECORDING;
 SEGGER_SYSVIEW_Start();
 SEGGER_SYSVIEW_GetSysDesc();
 SEGGER_SYSVIEW_SendTaskList();
 taskEXIT_CRITICAL();
}
