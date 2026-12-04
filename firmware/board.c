#include "board.h"
#ifdef QUADCOPTER_2
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#endif
#include "systemview/trace.h"
#define A 0x40020000u
#define B 0x40020400u
#define C 0x40020800u
#define I 0x40005400u
#define T 0x40000400u
#define U1 0x40011000u
#define U2 0x40004400u
#define U6 0x40011400u
#define DWT 0xE0001004u
#define I2C_TIMEOUT_CYCLES (CPU_HZ / 1000u * 2u)
static uint8_t pc[256],ble[256];
static volatile uint8_t ph,pt,bh,bt;
#ifndef QUADCOPTER_2
static uint8_t sb[256];
static volatile uint8_t sh,st;
#else
#define TIM2 0x40000000u
#define TIM4 0x40000800u
#define EXTI 0x40013c00u
#define DMA1 0x40026000u
#define DMA2 0x40026400u
#define DMA_USART2_TX (DMA1+0xa0u) /* Stream 6, channel 4 */
#define DMA_USART1_TX (DMA2+0xb8u) /* Stream 7, channel 4 */
#define USART_TX_DMA_REQUEST (1u<<7)
#define TX_DMA_ENABLE (1u<<0)
#define TX_DMA_FIFO (1u<<16)
#define TX_DMA_ERROR ((1u<<18)|(1u<<19))
#define TX_DMA_HALF (1u<<20)
#define TX_DMA_COMPLETE (1u<<21)
#define TX_DMA_FLAGS (TX_DMA_FIFO|TX_DMA_ERROR|TX_DMA_HALF|TX_DMA_COMPLETE)
#define UART_TX_SIZE 1024u
#define UART_TX_MASK (UART_TX_SIZE-1u)
typedef struct {
 uint32_t uart, dma, stream;
 unsigned flag_shift;
 volatile unsigned head, tail, inflight, fault;
 uint8_t buffer[UART_TX_SIZE];
} UartTx;
static UartTx pc_tx, ble_tx;
static unsigned i2c_error,i2c_failed_address,i2c_attempt_address;
typedef struct {
 uint32_t timer,gpio;
 uint8_t channel,pin;
} CapturePin;
typedef struct {
 uint32_t rising,rise_tick,updated,edges;
 uint16_t width;
 bool have_rising;
} Capture;
static const CapturePin capture_pins[4]={{TIM2,A,0,0},{TIM2,A,1,1},{TIM2,B,2,10},{TIM4,B,1,7}};
static volatile Capture capture[4];
static volatile RcPulseCapture throttle_pulse;
static volatile unsigned throttle_high_us,throttle_period_us;
static volatile uint32_t throttle_edge_ms;
#ifdef BENCH_LOAD_TEST
volatile uint32_t pwm_overcaptures[4];
#endif
#endif
static void bits(uint32_t reg,unsigned shift,uint32_t mask,uint32_t x){
 REG(reg)=(REG(reg)&~(mask<<shift))|(x<<shift);
}
static void pin(uint32_t port,unsigned n,unsigned mode,unsigned af,unsigned od,unsigned pull){
 bits(port+0x20+(n/8)*4,(n%8)*4,15,af);
 bits(port+0x04,n,1,od);bits(port+0x0c,n*2,3,pull);bits(port+0x08,n*2,3,1);
 bits(port,n*2,3,mode);
}
#ifdef QUADCOPTER_2
static void uart_tx_init(UartTx *tx,uint32_t uart,uint32_t dma,uint32_t stream,unsigned flag_shift,unsigned irq){
 tx->uart=uart;
 tx->dma=dma;
 tx->stream=stream;
 tx->flag_shift=flag_shift;
 REG(dma+0x0cu)=TX_DMA_FLAGS<<flag_shift;
 REG(stream+8u)=uart+4u;
 REG(stream)=(4u<<25)|(1u<<10)|(1u<<6)|(1u<<4)|(1u<<2)|(1u<<1);
 ((volatile uint8_t*)0xE000E400u)[irq]=0x70;
 REG(0xE000E100u+4u*(irq/32u))=1u<<(irq%32u);
}
#endif
static void i2c_init(void){
 REG(I)=1u<<15; REG(I)=0; REG(I+4)=16;
#ifdef Q2_FAST_I2C
 // PCLK1 is 16 MHz, duty is 2:1, and rounding CCR up keeps SCL below 400 kHz.
 REG(I+0x1c)=(1u<<15)|14u;
 REG(I+0x20)=5u;
#else
 REG(I+0x1c)=80u;
 REG(I+0x20)=17u;
#endif
 REG(I)=1;
}
#if !defined(QUADCOPTER_2) || defined(Q2_ESC_STOP)
static void esc_pins(unsigned mode){
 pin(A,6,mode,2,0,2);pin(A,7,mode,2,0,2);pin(B,0,mode,2,0,2);pin(B,1,mode,2,0,2);
}
static void esc_timer_init(void){
 REG(A+0x18)=((1u<<6)|(1u<<7))<<16;REG(B+0x18)=3u<<16;
 esc_pins(1);
 REG(T+0x28)=CPU_HZ/1000000u-1u;REG(T+0x2c)=19999;
 REG(T+0x18)=0x6868;REG(T+0x1c)=0x6868;REG(T+0x20)=0x1111;
 REG(T+0x14)=1;REG(T)=0x81;
}
#endif
#ifdef QUADCOPTER_2
static void receiver_pwm_init(void){
 REG(0x40023840u)|=(1u<<0)|(1u<<2);
 (void)REG(0x40023840u);
 REG(TIM2+0x28)=REG(TIM4+0x28)=CPU_HZ/1000000u-1u;
 REG(TIM2+0x2c)=UINT32_MAX;REG(TIM4+0x2c)=65535;
 for(unsigned i=0;i<4;i++){
  if(i==2)continue;
  const CapturePin c=capture_pins[i];
  pin(c.gpio,c.pin,2,1u+(c.timer==TIM4),0,2);
  bits(c.timer+0x18+(c.channel/2u)*4u,(c.channel%2u)*8u,0xff,0x31);
  bits(c.timer+0x20,c.channel*4u,0xf,0xb);
  REG(c.timer+0x0c)|=1u<<(1u+c.channel);
 }
#ifdef Q2_CH3_EXTI
 // PB10 remains the physical input. EXTI uses the CPU cycle counter as its time base.
 pin(B,10,0,0,0,2);
 REG(0x40023844u)|=1u<<14;(void)REG(0x40023844u);
 bits(0x40013810u,8,15,1); // SYSCFG_EXTICR3 maps line 10 to port B.
 REG(EXTI+8)|=1u<<10;REG(EXTI+0xc)|=1u<<10;
 REG(EXTI+0x14)=1u<<10;REG(EXTI)|=1u<<10;
 ((volatile uint8_t*)0xE000E400u)[40]=0x60;
 REG(0xE000E104u)=1u<<8;
#else
 // Both capture units use TI3 (PB10). CC4 is internal and uses no additional pin.
 pin(B,10,2,1,0,2);
 REG(TIM2+0x1c)=0x3231u; // Identical input filters, IC3 direct and IC4 indirect.
 bits(TIM2+0x20,8,0xff,0x31); // CC3 rising, CC4 falling.
 REG(TIM2+0x0c)|=(1u<<3)|(1u<<4);
#endif
 REG(TIM2+0x14)=REG(TIM4+0x14)=1;
 REG(TIM2+0x10)=REG(TIM4+0x10)=0;
 REG(TIM2)=REG(TIM4)=1;
 ((volatile uint8_t*)0xE000E400u)[28]=0x60;
 ((volatile uint8_t*)0xE000E400u)[30]=0x60;
 REG(0xE000E100u)=(1u<<28)|(1u<<30);
}
static void capture_irq(uint32_t timer,unsigned first,unsigned end){
 for(unsigned i=first;i<end;i++){
  const CapturePin c=capture_pins[i];
  const unsigned edge=1u<<(c.channel+1u),overrun=1u<<(c.channel+9u);
  const uint32_t status=REG(timer+0x10);
  if(!(status&edge))continue;
  const uint32_t count=REG(timer+0x34+c.channel*4u);
  const bool high=(REG(c.gpio+0x10)&(1u<<c.pin))!=0;
  const uint32_t after=REG(timer+0x10);
  volatile Capture *p=&capture[i];
  p->edges++;
  if(((status|after)&overrun)||(after&edge)){
#ifdef BENCH_LOAD_TEST
   pwm_overcaptures[i]++;
#endif
   REG(timer+0x10)=~overrun;
   p->have_rising=false;
   p->width=0;
  }else if(high){
   p->rising=count;
   p->rise_tick=xTaskGetTickCountFromISR();
   p->have_rising=true;
  }else if(p->have_rising){
   const uint16_t width=(uint16_t)(count-p->rising);
   p->have_rising=false;
   p->updated=xTaskGetTickCountFromISR();
   p->width=p->updated-p->rise_tick<=pdMS_TO_TICKS(3)&&width>=900u&&width<=2100u?width:0;
  }
 }
}
static void throttle_edge(bool rising,uint32_t ticks,unsigned ticks_per_us){
 volatile Capture *p=&capture[2];
 const uint32_t now=xTaskGetTickCountFromISR();
 if(now-throttle_edge_ms>=100u)throttle_pulse=(RcPulseCapture){0};
 throttle_edge_ms=now;
 p->edges++;
 unsigned high,period;
 if(!rc_pulse_edge(&throttle_pulse,rising,ticks,ticks_per_us,&high,&period))return;
 throttle_high_us=high;throttle_period_us=period;
 p->updated=now;
 p->width=rc_pulse_valid(high,period)?(uint16_t)high:0;
}
#ifdef Q2_CH3_EXTI
void EXTI15_10_IRQHandler(void){
 if(!(REG(EXTI+0x14)&(1u<<10)))return;
 TRACE_IRQ_BEGIN();
 REG(EXTI+0x14)=1u<<10;
 const uint32_t count=REG(DWT);
 const bool rising=(REG(B+0x10)&(1u<<10))!=0;
 throttle_edge(rising,count,CPU_HZ/1000000u);
 TRACE_IRQ_END();
}
#else
static void throttle_timer_irq(void){
 enum {cc3=1u<<3,cc4=1u<<4,overrun=(1u<<11)|(1u<<12)};
 const uint32_t status=REG(TIM2+0x10);
 if(!(status&(cc3|cc4|overrun)))return;
 const uint32_t rise=status&cc3?REG(TIM2+0x3c):0;
 const uint32_t fall=status&cc4?REG(TIM2+0x40):0;
 const uint32_t newer=REG(TIM2+0x10);
 if((status|newer)&overrun){
#ifdef BENCH_LOAD_TEST
  pwm_overcaptures[2]++;
#endif
  REG(TIM2+0x10)=~(uint32_t)overrun;
  throttle_pulse=(RcPulseCapture){0};capture[2].width=0;
  throttle_high_us=throttle_period_us=0;
  return;
 }
 // If both edges waited for the ISR, process the older timestamp first.
 if((status&(cc3|cc4))==(cc3|cc4)&&(int32_t)(fall-rise)<0){
  throttle_edge(false,fall,1);throttle_edge(true,rise,1);return;
 }
 if(status&cc3)throttle_edge(true,rise,1);
 if(status&cc4)throttle_edge(false,fall,1);
}
#endif
void TIM2_IRQHandler(void){
 TRACE_IRQ_BEGIN();
#ifndef Q2_CH3_EXTI
 throttle_timer_irq();
#endif
 capture_irq(TIM2,0,2);
 TRACE_IRQ_END();
}
void TIM4_IRQHandler(void){
 TRACE_IRQ_BEGIN();
 capture_irq(TIM4,3,4);
 TRACE_IRQ_END();
}
bool receiver_pwm_read(unsigned widths[4]){
 static bool initialized;
 if(!initialized){receiver_pwm_init();initialized=true;}
 bool ready=true;
 taskENTER_CRITICAL();
 const uint32_t now=xTaskGetTickCount();
 for(unsigned i=0;i<4;i++){
  if(now-capture[i].updated>=pdMS_TO_TICKS(100))capture[i].width=0;
  widths[i]=capture[i].width;
  ready=ready&&widths[i]!=0;
 }
 if(now-capture[2].updated>=pdMS_TO_TICKS(100)){
  throttle_high_us=throttle_period_us=0;
 }
 taskEXIT_CRITICAL();
 return ready;
}
BoardDiagnostics board_diagnostics(void){
 const uint32_t levels=REG(B+0x10);
 BoardDiagnostics result={
  .scl_high=(levels>>8)&1u,.sda_high=(levels>>9)&1u,
  .i2c_error=i2c_error,.i2c_address=i2c_failed_address,
  .ch3_capture_mode=
#ifdef Q2_CH3_EXTI
  2
#else
  1
#endif
 };
 taskENTER_CRITICAL();
 result.ch3_high_us=throttle_high_us;result.ch3_period_us=throttle_period_us;
 for(unsigned i=0;i<4;i++)result.edge_count[i]=capture[i].edges;
 taskEXIT_CRITICAL();
 return result;
}
#endif
void board_init(void){
 REG(0xE000EDFCu)|=1u<<24;REG(DWT)=0;REG(DWT-4)|=1;
 REG(0x40023830u)|=7;
 REG(0x40023840u)|=(1u<<21)|(1u<<17)|(1u<<1);
 REG(0x40023844u)|=(1u<<4)|(1u<<5);(void)REG(0x40023844u);
 pin(A,2,2,7,0,0);pin(A,3,2,7,0,1);
 pin(B,8,2,4,1,0);pin(B,9,2,4,1,0);
#ifdef QUADCOPTER_2
 pin(A,9,2,7,0,0);pin(A,10,2,7,0,1);
#ifdef Q2_ESC_STOP
 esc_timer_init();
#else
 pin(A,6,0,0,0,2);pin(A,7,0,0,0,2);pin(B,0,0,0,0,2);pin(B,1,0,0,0,2);
#endif
 REG(U1+8)=139;REG(U1+0xc)=(1u<<13)|(1u<<5)|(1u<<3)|(1u<<2);
#else
 pin(A,10,2,7,0,1);
 pin(A,4,0,0,0,2);
 pin(C,5,0,0,0,2);pin(C,6,2,8,0,0);pin(C,7,2,8,0,1);
 esc_timer_init();
 REG(U1+8)=160;REG(U1+0x10)=2u<<12;
 REG(U1+0xc)=(1u<<13)|(1u<<12)|(1u<<10)|(1u<<5)|(1u<<2);
 REG(U6+8)=139;REG(U6+0xc)=(1u<<13)|(1u<<5)|(1u<<3)|(1u<<2);
 ((volatile uint8_t*)0xE000E400u)[71]=0x70;REG(0xE000E108u)=1u<<7;
#endif
 REG(U2+8)=139;REG(U2+0xc)=(1u<<13)|(1u<<5)|(1u<<3)|(1u<<2);
#ifdef QUADCOPTER_2
 REG(0x40023830u)|=(1u<<21)|(1u<<22);
 (void)REG(0x40023830u);
 uart_tx_init(&pc_tx,U2,DMA1,DMA_USART2_TX,0,17);
 uart_tx_init(&ble_tx,U1,DMA2,DMA_USART1_TX,6,70);
#endif
 ((volatile uint8_t*)0xE000E400u)[37]=0x60;((volatile uint8_t*)0xE000E400u)[38]=0x70;
 REG(0xE000E104u)=(1u<<5)|(1u<<6);
 i2c_init();
}
static void rx_irq(uint32_t u,uint8_t*buf,volatile uint8_t *head,volatile uint8_t *tail){
 unsigned status=REG(u);
 if(status&0x2fu){uint8_t b=(uint8_t)REG(u+4),n=(uint8_t)(*head+1u);
  if((status&0x2fu)==0x20u&&n!=*tail){buf[*head]=b;*head=n;}
 }
}
#ifdef QUADCOPTER_2
void USART1_IRQHandler(void){
 TRACE_IRQ_BEGIN();
 rx_irq(U1,ble,&bh,&bt);
 TRACE_IRQ_END();
}
#else
void USART1_IRQHandler(void){rx_irq(U1,sb,&sh,&st);}
void USART6_IRQHandler(void){rx_irq(U6,ble,&bh,&bt);}
#endif
void USART2_IRQHandler(void){
 TRACE_IRQ_BEGIN();
 rx_irq(U2,pc,&ph,&pt);
 TRACE_IRQ_END();
}
static int pop(const uint8_t*b,volatile uint8_t*h,volatile uint8_t*t){
 uint8_t p=*t;if(p==*h)return -1;int c=b[p];*t=(uint8_t)(p+1);return c;
}
int rx_pc(void){return pop(pc,&ph,&pt);}
int rx_ble(void){return pop(ble,&bh,&bt);}
static void uart_put(uint32_t u,const char*s){for(;*s;s++){while(!(REG(u)&0x80u)){}REG(u+4)=(uint8_t)*s;}}
#ifdef QUADCOPTER_2
/* Only the telemetry task enqueues. The DMA interrupt retires bytes from the ring. */
static void uart_tx_start(UartTx *tx){
 if(tx->inflight||tx->fault||tx->head==tx->tail)return;
 const unsigned tail=tx->tail;
 tx->inflight=tx->head>tail?tx->head-tail:UART_TX_SIZE-tail;
 REG(tx->stream+0x0cu)=(uint32_t)(uintptr_t)&tx->buffer[tail];
 REG(tx->stream+4u)=tx->inflight;
 __asm volatile("dmb" ::: "memory");
 // The stream must be ready before the UART can issue a TX DMA request.
 REG(tx->stream)|=TX_DMA_ENABLE;
 REG(tx->uart+0x14u)|=USART_TX_DMA_REQUEST;
}
static void uart_tx_irq(UartTx *tx){
 TRACE_IRQ_BEGIN();
 const uint32_t status=(REG(tx->dma+4u)>>tx->flag_shift)&TX_DMA_FLAGS;
 REG(tx->dma+0x0cu)=status<<tx->flag_shift;
 if(status&TX_DMA_ERROR){
  tx->fault=status&TX_DMA_ERROR;
  REG(tx->uart+0x14u)&=~USART_TX_DMA_REQUEST;
  REG(tx->stream)&=~TX_DMA_ENABLE;
 }else if(!tx->fault&&(status&TX_DMA_COMPLETE)&&tx->inflight){
  REG(tx->uart+0x14u)&=~USART_TX_DMA_REQUEST;
  tx->tail=(tx->tail+tx->inflight)&UART_TX_MASK;
  tx->inflight=0;
  uart_tx_start(tx);
 }
 TRACE_IRQ_END();
}
void DMA1_Stream6_IRQHandler(void){uart_tx_irq(&pc_tx);}
void DMA2_Stream7_IRQHandler(void){uart_tx_irq(&ble_tx);}
static void uart_tx_poll_after_fault(UartTx *tx){
 while(REG(tx->stream)&TX_DMA_ENABLE)vTaskDelay(1);
 if(tx->inflight){
  const unsigned remaining=REG(tx->stream+4u);
  if(remaining<=tx->inflight)tx->tail=(tx->tail+tx->inflight-remaining)&UART_TX_MASK;
  tx->inflight=0;
 }
 while(tx->tail!=tx->head){
  while(!(REG(tx->uart)&0x80u)){}
  REG(tx->uart+4u)=tx->buffer[tx->tail];
  tx->tail=(tx->tail+1u)&UART_TX_MASK;
 }
}
static void uart_tx_enqueue(UartTx *tx,const char *s){
 size_t remaining=strlen(s);
 while(remaining){
  if(tx->fault){
   uart_tx_poll_after_fault(tx);
   uart_put(tx->uart,s);
   return;
  }
  const unsigned head=tx->head;
  size_t count=(tx->tail-head-1u)&UART_TX_MASK;
  if(count>UART_TX_SIZE-head)count=UART_TX_SIZE-head;
  if(count>remaining)count=remaining;
  if(!count){vTaskDelay(1);continue;}
  memcpy(&tx->buffer[head],s,count);
  taskENTER_CRITICAL();
  tx->head=(head+(unsigned)count)&UART_TX_MASK;
  uart_tx_start(tx);
  taskEXIT_CRITICAL();
  remaining-=count;
  s+=count;
 }
}
#endif
void pc_put(const char*s){
 TRACE_BEGIN(TRACE_USB_UART);
#ifdef QUADCOPTER_2
 uart_tx_enqueue(&pc_tx,s);
#else
 uart_put(U2,s);
#endif
 TRACE_END(TRACE_USB_UART);
}
#ifdef QUADCOPTER_2
void ble_put(const char*s){
 TRACE_BEGIN(TRACE_BLUETOOTH_UART);
 uart_tx_enqueue(&ble_tx,s);
 TRACE_END(TRACE_BLUETOOTH_UART);
}
bool ble_write_jumper(void){return true;} // Q2 permits RAM tuning.
bool bench_jumper(void){return false;}
#else
int rx_sbus(void){return pop(sb,&sh,&st);}
void ble_put(const char*s){uart_put(U6,s);}
bool ble_write_jumper(void){return (REG(C+0x10)&(1u<<5))!=0;}
bool bench_jumper(void){return (REG(A+0x10)&16u)!=0;}
#endif
#if !defined(QUADCOPTER_2) || defined(Q2_ESC_STOP)
void pwm_set(const unsigned us[4],bool enabled){
 static bool was;
 if(!enabled&&was)esc_pins(1);
 const uint32_t control=REG(T);
 REG(T)=control|(1u<<1); // Hold timer update events while writing the four preloads.
 for(unsigned j=0;j<4;j++)REG(T+0x34+j*4)=enabled?us[j]:0;
 REG(T)=control;
 if(enabled&&!was){REG(T+0x14)=1;esc_pins(2);}
 was=enabled;
}
#else
void pwm_set(const unsigned us[4],bool enabled){(void)us;(void)enabled;}
#endif
static bool event(unsigned mask){
 const uint32_t begin=REG(DWT);
 while((REG(I+0x14)&mask)!=mask){
  if((REG(I+0x14)&0x0f00u)||(uint32_t)(REG(DWT)-begin)>=I2C_TIMEOUT_CYCLES)return false;
 }
 return true;
}
static bool addr(uint8_t chip,bool read){
 REG(I)|=0x100u;if(!event(1))return false;
 REG(I+0x10)=(uint32_t)(chip*2u+read);return event(2);
}
static void clraddr(void){(void)REG(I+0x14);(void)REG(I+0x18);}
static bool bus_ready(void){
 const uint32_t begin=REG(DWT);
 while(REG(I+0x18)&2u){
  if((uint32_t)(REG(DWT)-begin)>=I2C_TIMEOUT_CYCLES)return false;
 }
 return true;
}
static bool reg_select(uint8_t chip,uint8_t reg){
#ifdef QUADCOPTER_2
 i2c_attempt_address=chip;
#endif
 // A preceding write may request STOP and return before the bus goes idle.
 if(!bus_ready()||!addr(chip,false))return false;
 clraddr();REG(I+0x10)=reg;return event(4);
}
#ifdef QUADCOPTER_2
enum { SCL=1u<<8, SDA=1u<<9 };
static void i2c_half_period(void){
 const uint32_t start=REG(DWT);
 while((uint32_t)(REG(DWT)-start)<CPU_HZ/200000u){}
}
static void i2c_clear_bus(void){
 if((REG(B+0x10)&(SCL|SDA))!=SCL)return;
 REG(I)=0;
 REG(B+0x18)=SCL|SDA;
 pin(B,8,1,4,1,0);
 pin(B,9,1,4,1,0);
 for(unsigned pulse=0;pulse<9 && !(REG(B+0x10)&SDA);pulse++){
  REG(B+0x18)=SCL<<16;
  i2c_half_period();
  REG(B+0x18)=SCL;
  i2c_half_period();
  if(!(REG(B+0x10)&SCL))break;
 }
 if((REG(B+0x10)&(SCL|SDA))==(SCL|SDA)){
  // Follow the recovery clocks with STOP while both lines are controllable.
  REG(B+0x18)=SCL<<16;
  i2c_half_period();
  REG(B+0x18)=SDA<<16;
  i2c_half_period();
  REG(B+0x18)=SCL;
  i2c_half_period();
  REG(B+0x18)=SDA;
  i2c_half_period();
 }
 pin(B,8,2,4,1,0);
 pin(B,9,2,4,1,0);
}
#endif
static bool fail(void){
#ifdef QUADCOPTER_2
 i2c_failed_address=i2c_attempt_address;
 i2c_error=(REG(I+0x14)&0x0f00u)|((REG(I+0x18)&2u)?2u:0u);
 if(!i2c_error)i2c_error=1u;
#endif
 REG(I)|=0x200u;
#ifdef QUADCOPTER_2
 if(i2c_error==2u)i2c_clear_bus();
#endif
 i2c_init();
 return false;
}
bool i2c_write(uint8_t chip,uint8_t reg,uint8_t value){
 if(!reg_select(chip,reg))return fail();
 REG(I+0x10)=value;if(!event(4))return fail();REG(I)|=0x200u;return true;
}
bool i2c_command(uint8_t chip,uint8_t command){
 if(!reg_select(chip,command))return fail();
 REG(I)|=0x200u;
 return true;
}
static bool i2c_receive(uint8_t chip,uint8_t*d,unsigned n){
 if(n==2)REG(I)|=0x800u;else REG(I)&=~0x800u;
 // For two bytes POS moves the NACK to the second byte before ADDR is released.
 if(n>2)REG(I)|=0x400u;else REG(I)&=~0x400u;
 if(!addr(chip,true))return fail();
 if(n==1){
  __asm volatile("cpsid i":::"memory");
  clraddr();REG(I)|=0x200u;
  __asm volatile("cpsie i":::"memory");
  if(!event(0x40))return fail();
  *d=(uint8_t)REG(I+0x10);return true;
 }
 if(n==2){
  clraddr();
  if(!event(4))return fail();
  __asm volatile("cpsid i":::"memory");
  REG(I)|=0x200u;
  d[0]=(uint8_t)REG(I+0x10);d[1]=(uint8_t)REG(I+0x10);
  __asm volatile("cpsie i":::"memory");
  return true;
 }
 clraddr();
 while(n>3){if(!event(0x40))return fail();*d++=(uint8_t)REG(I+0x10);n--;}
 if(!event(4))return fail();
 REG(I)&=~0x400u;*d++=(uint8_t)REG(I+0x10);
 if(!event(4))return fail();
 __asm volatile("cpsid i":::"memory");
 REG(I)|=0x200u;*d++=(uint8_t)REG(I+0x10);*d=(uint8_t)REG(I+0x10);
 __asm volatile("cpsie i":::"memory");
 return true;
}
bool i2c_read(uint8_t chip,uint8_t reg,uint8_t*d,unsigned n){
 if(!n||!reg_select(chip,reg))return fail();
 return i2c_receive(chip,d,n);
}
bool i2c_command_read(uint8_t chip,uint8_t command,uint8_t*d,unsigned n){
 if(!n||!i2c_command(chip,command))return false;
 if(!bus_ready())return fail();
 return i2c_receive(chip,d,n);
}
#define IWD 0x40003000u
void watchdog_start(void){REG(IWD)=0xcccc;REG(IWD)=0x5555;REG(IWD+4)=3;REG(IWD+8)=499;while(REG(IWD+0xc)&3u){}REG(IWD)=0xaaaa;}
void watchdog_feed(void){REG(IWD)=0xaaaa;}
