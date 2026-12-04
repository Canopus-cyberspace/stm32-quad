#pragma once
#include <stdbool.h>
#include <stdint.h>
#define REG(a) (*(volatile uint32_t *)(a))
#define CPU_HZ 16000000u
void board_init(void);
bool bench_jumper(void);
void pwm_set(const unsigned us[4],bool enabled);
#ifdef QUADCOPTER_2
typedef struct {
 uint32_t edge_count[4];
 unsigned scl_high,sda_high,i2c_error,i2c_address,imu_address;
 unsigned ch3_high_us,ch3_period_us,ch3_capture_mode;
} BoardDiagnostics;
typedef struct {uint32_t rising,falling;bool have_rising,have_falling;} RcPulseCapture;
static inline bool rc_pulse_edge(volatile RcPulseCapture *capture,bool rising,uint32_t ticks,
                                 unsigned ticks_per_us,unsigned *high_us,unsigned *period_us){
 if(!rising){
  if(capture->have_falling){capture->have_rising=false;capture->have_falling=false;}
  else if(capture->have_rising){capture->falling=ticks;capture->have_falling=true;}
  return false;
 }
 const bool paired=capture->have_rising&&capture->have_falling;
 if(paired){
  *period_us=(ticks-capture->rising)/ticks_per_us;
  *high_us=(capture->falling-capture->rising)/ticks_per_us;
 }
 capture->rising=ticks;capture->have_rising=true;capture->have_falling=false;
 return paired;
}
static inline bool rc_pulse_valid(unsigned high,unsigned period){
 return high>=900u&&high<=2100u&&period>=4000u&&period<=40000u&&high<period;
}
bool receiver_pwm_read(unsigned widths[4]);
BoardDiagnostics board_diagnostics(void);
#ifdef Q2_ESC_STOP
typedef struct {uint32_t low_since;bool tracking;} EscStopGate;
static inline bool esc_stop_check(EscStopGate *gate,bool *request,bool receiver_ready,unsigned throttle,
                                  unsigned low_us,uint32_t now_ms,uint32_t heartbeat_ms){
 const unsigned margin_us=25;
 const bool low=receiver_ready&&throttle>=low_us-margin_us&&throttle<=low_us+margin_us;
 if(!low||now_ms-heartbeat_ms>=550u)*request=false;
 if(!*request){gate->tracking=false;return false;}
 if(!gate->tracking){gate->low_since=now_ms;gate->tracking=true;}
 return now_ms-gate->low_since>=200u;
}
#endif
#else
int rx_sbus(void);
#endif
int rx_pc(void);
void pc_put(const char *s);
int rx_ble(void);
void ble_put(const char *s);
bool ble_write_jumper(void);
bool i2c_read(uint8_t chip,uint8_t reg,uint8_t *dst,unsigned n);
bool i2c_write(uint8_t chip,uint8_t reg,uint8_t value);
bool i2c_command(uint8_t chip,uint8_t command);
bool i2c_command_read(uint8_t chip,uint8_t command,uint8_t *dst,unsigned n);
void watchdog_start(void);
void watchdog_feed(void);
