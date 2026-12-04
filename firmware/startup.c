#include <stddef.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
extern uint32_t _stack,_sidata,_sdata,_edata,_sbss,_ebss,_heap,_heap_end;
extern const uintptr_t vectors[];
extern void SVC_Handler(void),PendSV_Handler(void),SysTick_Handler(void);
extern void USART1_IRQHandler(void),USART2_IRQHandler(void);
#ifdef QUADCOPTER_2
extern void TIM2_IRQHandler(void),TIM4_IRQHandler(void);
extern void DMA1_Stream6_IRQHandler(void),DMA2_Stream7_IRQHandler(void);
#ifdef Q2_CH3_EXTI
extern void EXTI15_10_IRQHandler(void);
#endif
#else
extern void USART6_IRQHandler(void);
#endif
extern int main(void);
static void fault(void){__asm volatile("cpsid i");for(;;){}}
void reset(void){
 *(volatile uint32_t*)0xe000ed08=(uintptr_t)vectors;
 *(volatile uint32_t*)0xe000ed88|=0xfu<<20;
 __asm volatile("dsb\nisb");
 for(volatile uint32_t*d=&_sdata;d<&_edata;d++)*d=(&_sidata)[d-&_sdata];
 for(volatile uint32_t*d=&_sbss;d<&_ebss;) *d++=0;
 (void)main();fault();
}
void vApplicationStackOverflowHook(TaskHandle_t task,char*name){(void)task;(void)name;fault();}
void *_sbrk(ptrdiff_t n){
 static char *cur;
 if(!cur)cur=(char*)&_heap;
 if(n<0||n>((char*)&_heap_end-cur))return (void*)-1;
 char*before=cur;cur+=n;return before;
}
__attribute__((section(".vectors"),used))
const uintptr_t vectors[16+85]={
 [0]=(uintptr_t)&_stack,[1]=(uintptr_t)reset,[2]=(uintptr_t)fault,[3]=(uintptr_t)fault,
 [4]=(uintptr_t)fault,[5]=(uintptr_t)fault,[6]=(uintptr_t)fault,
#ifdef BENCH_WIRELESS_SLOT
 [7]=0x31505041u,[8]=0x401u,
#endif
 [11]=(uintptr_t)SVC_Handler,[12]=(uintptr_t)fault,[14]=(uintptr_t)PendSV_Handler,[15]=(uintptr_t)SysTick_Handler,
#ifdef QUADCOPTER_2
 [16+17]=(uintptr_t)DMA1_Stream6_IRQHandler,
 [16+70]=(uintptr_t)DMA2_Stream7_IRQHandler,
 [16+28]=(uintptr_t)TIM2_IRQHandler,[16+30]=(uintptr_t)TIM4_IRQHandler,
#ifdef Q2_CH3_EXTI
 [16+40]=(uintptr_t)EXTI15_10_IRQHandler,
#endif
#else
 [16+71]=(uintptr_t)USART6_IRQHandler,
#endif
 [16+37]=(uintptr_t)USART1_IRQHandler,[16+38]=(uintptr_t)USART2_IRQHandler
};
