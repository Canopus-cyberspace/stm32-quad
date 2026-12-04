#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "core.h"
#include "bench_aux.h"
#include "vertical.h"
#include "board.h"
#include "systemview/trace.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {CMD_PID,CMD_ACCEL,CMD_MAG};
typedef struct {bool ble;unsigned kind,axis;float v[6];MagCal mag;} Command;
typedef struct {
 unsigned long ms;Vec pose,raw,gyro,goal;unsigned pwm[4],status,ch[6];AuxSample sensors;
 float imu_yaw,mag_innovation,mag_trim;unsigned fusion;
 float collective;Vec requested,allocated,derivative,integral;
 float gravity_norm,gravity_cos,gravity_weight;
 VerticalSample vertical;
#ifdef QUADCOPTER_2
 BoardDiagnostics diagnostics;
#endif
} Sample;
static QueueHandle_t data_q,cmd_q;
static volatile TickType_t hb;
static volatile bool bench_requested;
#ifdef BENCH_LOAD_TEST
static TaskHandle_t load_task;
static volatile TickType_t load_until;
static volatile unsigned load_ms;
static volatile uint32_t load_checksum;
/* Read through SWD while the bench firmware runs. Durations are DWT cycles. */
volatile struct {
 uint32_t control_cycles, deadline_misses, longest_control, invalid_pwm_cycles;
 uint32_t usb_frames, bluetooth_frames, load_windows;
} bench_load_stats;

static void bench_load(void *unused){
 (void)unused;
 uint32_t value=1;
 for(;;){
  TickType_t start=xTaskGetTickCount();
  const unsigned duration=load_ms;
  if(!duration||(int32_t)(start-load_until)>=0){
   ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
   continue;
  }
  const uint32_t started=REG(0xe0001004u);
  do {
   for(unsigned i=0;i<32;i++)value=value*1664525u+1013904223u;
   load_checksum=value;
  } while((uint32_t)(REG(0xe0001004u)-started)<duration*(CPU_HZ/1000u));
  bench_load_stats.load_windows++;
  vTaskDelayUntil(&start,pdMS_TO_TICKS(20));
 }
}
#endif
#ifdef Q2_ESC_STOP
static const unsigned esc_stop_pulses[4]={Q2_STOP_1,Q2_STOP_2,Q2_STOP_3,Q2_STOP_4};
#endif
#ifdef QUADCOPTER_2
static const float accel_lsb=2048.f,gyro_lsb=16.4f;
#else
static const float accel_lsb=8192.f,gyro_lsb=65.5f;
#endif
static bool mpu_init(uint8_t a){
 uint8_t id;
 const bool awake=i2c_read(a,0x75,&id,1)&&id==0x68&&i2c_write(a,0x6b,0x01)&&i2c_write(a,0x19,4);
#ifdef QUADCOPTER_2
 // Enable the auxiliary I2C bypass so the GY-86 compass is visible to the MCU.
 return awake&&i2c_write(a,0x1a,1)&&i2c_write(a,0x1b,0x18)&&i2c_write(a,0x1c,0x18)&&
  i2c_write(a,0x6a,0)&&i2c_write(a,0x37,2);
#else
 return awake&&
  i2c_write(a,0x1a,3)&&i2c_write(a,0x1b,8)&&i2c_write(a,0x1c,8);
#endif
}
static int16_t be(const uint8_t *b){return (int16_t)((uint16_t)b[0]<<8|b[1]);}
static void control(void *p){
 (void)p;uint8_t addr=0;TickType_t now=xTaskGetTickCount(),stamp=now,then=now;
 bool bench=false;
#ifdef Q2_ESC_STOP
 EscStopGate esc_stop={0};
#endif
#ifndef QUADCOPTER_2
 BenchReceiver receiver={0};
#endif
 Att q={.w=1},reference={.w=1};PID pp[3]={0};
 MagCal compass={0};MagAid aid={0};
 AttitudeContinuity continuity={0};
 static MagHistory mag_history;
 static VerticalTracker vertical;float vertical_bias=0;
 ImuBoot boot={0};
 Vec offset={0},scale={1,1,1},pose={0},raw={0},gyro={0};
 unsigned cycle=0;
 for(unsigned j=0;j<3;j++)pp[j]=bench_pid_defaults[j];
 watchdog_start();
 for(;;){
  now=xTaskGetTickCount();float dt=clampf((float)(now-then)*.001f,.003f,.02f);then=now;
#ifdef BENCH_SYSTEMVIEW
  systemview_poll((uint32_t)now);
#endif
#ifdef BENCH_LOAD_TEST
  const uint32_t control_started=REG(0xe0001004u);
#endif
  TRACE_BEGIN(TRACE_CONTROL);
  const AuxSample magnetic=aux_sample((uint32_t)now);
  AttitudeResult attitude_result={0};float vertical_input=NAN;
  Vec corrected_rate={0},corrected={0};
  TRACE_BEGIN(TRACE_IMU_I2C);
  if(!addr&&cycle%40==0){if(mpu_init(0x68))addr=0x68;else if(mpu_init(0x69))addr=0x69;}
  uint8_t bytes[14];const bool imu=addr&&i2c_read(addr,0x3b,bytes,14);
  TRACE_END(TRACE_IMU_I2C);
  if(imu){
   raw=(Vec){be(bytes)/accel_lsb,be(bytes+2)/accel_lsb,be(bytes+4)/accel_lsb};
   gyro=(Vec){be(bytes+8)/gyro_lsb,be(bytes+10)/gyro_lsb,be(bytes+12)/gyro_lsb};
   corrected=accel_calibrate(raw,offset,scale);
  }
  if(imu_boot_update(&boot,corrected,gyro,(uint32_t)now,imu)){
   attitude_level(&q,boot.gravity);
   reference=q;
   vertical_bias=vertical_acceleration(&q,boot.gravity);
  }
  if(boot.ready){
   corrected_rate=imu_boot_rate(&boot,gyro);
   attitude_result=flight_attitude_update(&q,&reference,&aid,&mag_history,&continuity,corrected_rate,corrected,
      dt,(uint32_t)now,imu,compass,magnetic.mag,magnetic.mag_ms,(magnetic.flags&1u)!=0,!bench&&!bench_requested);
   if(attitude_result.imu&ATTITUDE_USABLE){
    pose=angles(&q);
    vertical_input=vertical_imu_input(&q,raw,corrected,gyro);
   }
  }
  if(!imu&&cycle%5==0)addr=0;
#ifdef QUADCOPTER_2
  unsigned widths[4];
  const bool rc=receiver_pwm_read(widths);
  const ReceiverCommand input={0};
  const unsigned profile_flag=128;
#ifdef Q2_ESC_STOP
  bool request=bench_requested;
  const TickType_t heartbeat=hb;
  const bool esc_active=esc_stop_check(&esc_stop,&request,rc,widths[2],Q2_RC_LOW_US,xTaskGetTickCount(),heartbeat);
  if(!request)bench_requested=false;
  const unsigned mode_flag=8;
#else
  const bool esc_active=false;
  const unsigned mode_flag=0;
#endif
#else
  const bool interlock=bench_requested&&(now-hb)<550&&bench_jumper()&&(attitude_result.imu&ATTITUDE_USABLE);
  bench_receiver_begin(&receiver,(uint32_t)now,interlock);
  for(int b;(b=rx_sbus())>=0;)bench_receiver_byte(&receiver,(uint8_t)b);
  const ReceiverCommand input=bench_receiver_command(&receiver);
  const bool rc=(input.status&BENCH_RX_READY)!=0;
  bench=(input.status&BENCH_RX_ARMED)!=0;
  const bool esc_active=bench;
  const unsigned mode_flag=bench_jumper()?8u:0u;
  const unsigned profile_flag=0;
#endif
  Command c;
  if(xQueueReceive(cmd_q,&c,0)==pdTRUE&&!bench&&!bench_requested&&(!c.ble||ble_write_jumper())){
   if(c.kind==CMD_ACCEL){
    offset=(Vec){c.v[0],c.v[1],c.v[2]};scale=(Vec){c.v[3],c.v[4],c.v[5]};
    q=reference=(Att){.w=1};aid=(MagAid){0};
    mag_history.count=0;
    boot=(ImuBoot){0};continuity=(AttitudeContinuity){0};attitude_result=(AttitudeResult){0};
    pose=(Vec){0};vertical_bias=0;
    memset(&vertical,0,sizeof vertical);vertical_input=NAN;
   }
   else if(c.kind==CMD_MAG){compass=c.mag;aid=(MagAid){0};mag_history.count=0;}
   else pp[c.axis]=(PID){.kp=c.v[0],.ki=c.v[1],.kd=c.v[2]};
  }
  const Vec goal=input.goal;
  const Vec rate=attitude_result.imu&ATTITUDE_USABLE?attitude_rates(&q,corrected_rate):(Vec){NAN,NAN,NAN};
  const float collective=input.collective;
  ControlOutput control_output;
  flight_control_update(pp,goal,pose,rate,dt,collective,bench,true,&control_output);
#ifdef Q2_ESC_STOP
  const unsigned *pulses=esc_stop_pulses;
#else
  const unsigned *pulses=control_output.pulses;
#endif
  pwm_set(pulses,esc_active);
  // I2C is owned by this task. At most one short auxiliary transaction
  // is scheduled per tick, after IMU and PWM have been serviced.
  TRACE_BEGIN(TRACE_AUX_I2C);
  aux_step((uint32_t)now);
  TRACE_END(TRACE_AUX_I2C);
  const AuxSample sensors=aux_sample((uint32_t)now);
  vertical_update(&vertical,vertical_input,vertical_bias,dt,(uint32_t)now,sensors.pa,sensors.model,sensors.baro_ms);
  if(cycle%10==0){
   Sample s={.ms=(unsigned long)now,.pose=pose,.raw=raw,.gyro=gyro,.goal=goal,
    .status=(imu?1u:0u)|(rc?2u:0u)|(esc_active?4u:0u)|mode_flag|(boot.ready?16u:0u)|
     (ble_write_jumper()?32u:0u)|(attitude_result.imu&ATTITUDE_WAITING?64u:0u)|profile_flag,
    .sensors=sensors,.imu_yaw=angles(&reference).z,
    .mag_innovation=aid.innovation,.mag_trim=aid.rate_trim,.fusion=attitude_result.mag,.collective=collective,
    .requested=control_output.requested,.allocated=control_output.allocated,
    .derivative=control_output.derivative,.integral=control_output.integral,
    .gravity_norm=q.gravity_norm,.gravity_cos=q.gravity_cos,.gravity_weight=q.gravity_weight,
    .vertical=vertical_sample(&vertical,(uint32_t)now)};
   for(unsigned j=0;j<4;j++)s.pwm[j]=esc_active?pulses[j]:0;
#ifdef QUADCOPTER_2
   for(unsigned j=0;j<4;j++)s.ch[j]=widths[j];
   s.diagnostics=board_diagnostics();
   s.diagnostics.imu_address=addr;
#else
   for(unsigned j=0;j<6;j++)s.ch[j]=receiver.decoder.ch[j];
#endif
   xQueueOverwrite(data_q,&s);
  }
  watchdog_feed();cycle++;
  TRACE_END(TRACE_CONTROL);
#ifdef BENCH_LOAD_TEST
  const uint32_t control_cycles=REG(0xe0001004u)-control_started;
  if(control_cycles>bench_load_stats.longest_control)bench_load_stats.longest_control=control_cycles;
  if(!rc)bench_load_stats.invalid_pwm_cycles++;
  bench_load_stats.control_cycles++;
  if(xTaskDelayUntil(&stamp,pdMS_TO_TICKS(5))==pdFALSE)bench_load_stats.deadline_misses++;
#else
  vTaskDelayUntil(&stamp,pdMS_TO_TICKS(5));
#endif
 }
}
static bool safe(float x,float min,float max){return isfinite(x)&&x>=min&&x<=max;}
static bool ble_live;
static TickType_t ble_last,ble_next;
static void line(const char*s,bool bt){
 void (*reply)(const char*)=bt?ble_put:pc_put;
 Command c={.ble=bt};char excess;
 if(!bench_transport_allowed(s,bt,ble_write_jumper())){reply("E,BLE_WRITE_GATED\n");return;}
#ifdef BENCH_LOAD_TEST
 unsigned work;
 if(!bt&&sscanf(s,"L,%u%c",&work,&excess)==1&&work<=19){
  taskENTER_CRITICAL();
  load_until=xTaskGetTickCount()+pdMS_TO_TICKS(15000);
  load_ms=work;
  bench_load_stats.longest_control=0;
  taskEXIT_CRITICAL();
  xTaskNotifyGive(load_task);
  reply("A,LOAD\n");
  return;
 }
#endif
 if(bt&&!strcmp(s,"Q")){ble_last=xTaskGetTickCount();if(!ble_live)ble_next=ble_last;ble_live=true;return;}
 if(!strcmp(s,"H")){hb=xTaskGetTickCount();return;}
 if(!strcmp(s,"B,0")){bench_requested=false;if(bt)reply("A,PWM_OFF\n");return;}
 if(!strcmp(s,"B,1")){
#if defined(QUADCOPTER_2) && !defined(Q2_ESC_STOP)
  reply("E,Q2_ESC_LOCKED\n");
#else
  hb=xTaskGetTickCount();bench_requested=true;
#endif
  return;
 }
 if(sscanf(s,"P,%u,%f,%f,%f%c",&c.axis,c.v,c.v+1,c.v+2,&excess)==4&&c.axis<3&&
    safe(c.v[0],0,.15f)&&safe(c.v[1],0,.1f)&&safe(c.v[2],0,.06f)){
  if(!bench_requested&&xQueueSend(cmd_q,&c,0)==pdPASS){reply("A,PID\n");return;}
 }
 if(sscanf(s,"C,%f,%f,%f,%f,%f,%f%c",c.v,c.v+1,c.v+2,c.v+3,c.v+4,c.v+5,&excess)==6){
  c.kind=CMD_ACCEL;for(unsigned j=0;j<6;j++)if(!safe(c.v[j],j<3?-.45f:.65f,j<3?.45f:1.45f)){reply("E,CAL_RANGE\n");return;}
  if(!bench_requested&&xQueueSend(cmd_q,&c,0)==pdPASS){reply("A,CAL\n");return;}
 }
 if(!strncmp(s,"M,",2)){
  c.kind=CMD_MAG;
  if(!mag_parse_cal(s,&c.mag)){
   reply("E,MAG_RANGE\n");return;
  }
  if(!bench_requested&&xQueueSend(cmd_q,&c,0)==pdPASS){reply(c.mag.field?"A,MAG\n":"A,MAG_OFF\n");return;}
 }
 reply("E,COMMAND_OR_INTERLOCK\n");
}
typedef struct {char in[128],status[24];unsigned n,status_len;bool dropping,module_status;} LineInput;
static void pump(LineInput *f,int (*readbyte)(void),bool bt){
 for(unsigned k=0;k<80;k++){
  const int b=readbyte();if(b<0)break;
#ifndef QUADCOPTER_2
  // RN4871 status indications share its UART and are wrapped in percent signs.
  if(bt&&b=='%'){
   if(f->module_status&&f->status_len==10&&!memcmp(f->status,"DISCONNECT",10)){
    ble_live=false;f->n=0;f->dropping=false;
   }
   f->module_status=!f->module_status;f->status_len=0;continue;
  }
  if(f->module_status){
   if(b=='\n'){f->module_status=false;f->n=0;f->dropping=false;}
   else if(f->status_len<sizeof(f->status))f->status[f->status_len++]=(char)b;
   continue;
  }
#endif
  if(b=='\n'){if(f->n&&!f->dropping){f->in[f->n]=0;line(f->in,bt);}f->n=0;f->dropping=false;}
  else if(b!='\r'&&!f->dropping){if(f->n+1<sizeof(f->in))f->in[f->n++]=(char)b;else f->dropping=true;}
 }
}
static void telemetry(void*p){
 (void)p;static LineInput usb,bt;static char out[320],extra[140],fusion[92],allocation[128],gravity[80],height[112];unsigned frame=0;
 pc_put("V,F401-BENCH,21\n");
 for(;;){
  pump(&usb,rx_pc,false);pump(&bt,rx_ble,true);
  Sample s;
  if(xQueueReceive(data_q,&s,0)==pdTRUE){
   TRACE_BEGIN(TRACE_TELEMETRY);
   snprintf(out,sizeof(out),"T,%lu,%u,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
    s.ms,s.status,s.pose.x,s.pose.y,s.pose.z,s.raw.x,s.raw.y,s.raw.z,s.gyro.x,s.gyro.y,s.gyro.z,
    s.goal.x,s.goal.y,s.goal.z,s.pwm[0],s.pwm[1],s.pwm[2],s.pwm[3],s.ch[0],s.ch[1],s.ch[2],s.ch[3],s.ch[4],s.ch[5]);
   pc_put(out);
#ifdef BENCH_LOAD_TEST
   bench_load_stats.usb_frames++;
#endif
   const AuxSample a=s.sensors;
   snprintf(extra,sizeof(extra),"S,%lu,%u,%.2f,%.2f,%.2f,%.1f,%.2f,%u\n",
            s.ms,a.flags,a.mag.x,a.mag.y,a.mag.z,a.pa,a.temp,a.model);
   const uint32_t mag_delay=a.flags&1u?a.mag_read_ms-a.mag_ms:0;
   snprintf(fusion,sizeof(fusion),"F,%lu,%u,%.2f,%.2f,%.1f,%.3f,%lu\n",
     s.ms,s.fusion,s.imu_yaw,s.pose.z,s.mag_innovation,s.mag_trim,(unsigned long)mag_delay);
   const bool driving=(s.status&132u)==4u;
   if(driving)snprintf(allocation,sizeof(allocation),"U,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
    s.ms,s.collective,s.requested.x,s.requested.y,s.requested.z,s.allocated.x,s.allocated.y,s.allocated.z,
    s.derivative.x,s.derivative.y,s.derivative.z,s.integral.x,s.integral.y,s.integral.z);
   const bool has_attitude=(s.status&81u)==17u;
   if(has_attitude)snprintf(gravity,sizeof(gravity),"G,%lu,%.3f,%.2f,%.3f\n",s.ms,s.gravity_norm,
     acosf(clampf(s.gravity_cos,-1,1))/DEG,s.gravity_weight);
   const bool usb_sensors=!(frame++%2);
   const TickType_t now=xTaskGetTickCount();
   if(ble_live&&now-ble_last>pdMS_TO_TICKS(2600))ble_live=false;
   const bool ble_sensors=ble_live&&(int32_t)(now-ble_next)>=0;
#ifdef QUADCOPTER_2
   if(usb_sensors||ble_sensors){
    char diagnostic[128];
    const BoardDiagnostics d=s.diagnostics;
    snprintf(diagnostic,sizeof(diagnostic),"D,%lu,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%u,%u,%u\n",
     s.ms,d.scl_high,d.sda_high,d.imu_address,d.i2c_address,d.i2c_error,
     (unsigned long)d.edge_count[0],(unsigned long)d.edge_count[1],
     (unsigned long)d.edge_count[2],(unsigned long)d.edge_count[3],d.ch3_high_us,d.ch3_period_us,d.ch3_capture_mode);
    if(usb_sensors)pc_put(diagnostic);
    if(ble_sensors)ble_put(diagnostic);
   }
#endif
   if(usb_sensors||ble_sensors){
    const VerticalSample z=s.vertical;
    const uint32_t delay=s.sensors.flags&2u?s.sensors.baro_read_ms-s.sensors.baro_ms:0;
    snprintf(height,sizeof(height),"Z,%lu,%u,%.3f,%.3f,%.3f,%lu,%.2f,%.3f,%lu,%lu\n",s.ms,z.flags,z.height,z.rate,z.sigma,
     (unsigned long)z.age_ms,z.reference_pa,z.pressure_sigma,(unsigned long)delay,(unsigned long)z.imu_bridges);
   }
   if(usb_sensors){pc_put(extra);if(has_attitude){pc_put(fusion);pc_put(gravity);}if(driving)pc_put(allocation);pc_put(height);}
   if(ble_sensors){
    ble_put(out);ble_put(extra);if(has_attitude){ble_put(fusion);ble_put(gravity);}if(driving)ble_put(allocation);ble_put(height);
#ifdef BENCH_LOAD_TEST
    bench_load_stats.bluetooth_frames++;
#endif
    ble_next=now+pdMS_TO_TICKS(240);
   }
   TRACE_END(TRACE_TELEMETRY);
  }
  vTaskDelay(pdMS_TO_TICKS(4));
 }
}
int main(void){
 board_init();
#ifdef BENCH_SYSTEMVIEW
 SEGGER_SYSVIEW_Conf();
#endif
 cmd_q=xQueueCreate(6,sizeof(Command));data_q=xQueueCreate(1,sizeof(Sample));
 if(!cmd_q||!data_q)return 1;
 if(xTaskCreate(control,"CONTROL",768,0,3,0)!=pdPASS||xTaskCreate(telemetry,"VCP",1024,0,2,0)!=pdPASS)return 1;
#ifdef BENCH_LOAD_TEST
 if(xTaskCreate(bench_load,"LOAD",192,0,1,&load_task)!=pdPASS)return 1;
#endif
 vTaskStartScheduler();return 1;
}
