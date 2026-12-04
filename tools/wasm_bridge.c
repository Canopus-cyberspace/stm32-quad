/* Browser ABI. Control and estimation implementations live in firmware/. */
#include "core.h"
#include "vertical.h"
#include <math.h>
#include <stddef.h>

#if defined(__wasm__)
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif

static float io[64];
static Att fused={.w=1},inertial={.w=1};
static ImuBoot boot;
static float vertical_bias;
static MagAid aid;
static MagHistory history;
static AttitudeContinuity continuity;
static PID controllers[3];
static PidPolicy policy;
static PID angle_difference;
static float previous_yaw;
static bool have_yaw;
static VerticalTracker tracker;
static VerticalObserver observer;
static AltitudeHold hold;
static BenchReceiver receiver;
static uint8_t receiver_bytes[256];

static Vec vec(const float *p){return (Vec){p[0],p[1],p[2]};}
static void store(float *p,Vec v){p[0]=v.x;p[1]=v.y;p[2]=v.z;}
static MagCal magcal(const float *p){return (MagCal){vec(p),vec(p+3),p[6],vec(p+7)};}

EXPORT(bench_io) float *bench_io(void){return io;}
EXPORT(bench_imu_boot_reset) void bench_imu_boot_reset(void){boot=(ImuBoot){0};}
EXPORT(bench_imu_boot_sample) unsigned bench_imu_boot_sample(uint32_t now,unsigned valid){
 const Vec accel=accel_calibrate(vec(io),vec(io+6),vec(io+9));
 imu_boot_update(&boot,accel,vec(io+3),now,valid!=0);
 store(io,boot.gravity);store(io+3,boot.gyro);io[6]=(float)boot.samples;
 return boot.ready;
}
EXPORT(bench_receiver_buffer) uint8_t *bench_receiver_buffer(void){return receiver_bytes;}
EXPORT(bench_receiver_step) unsigned bench_receiver_step(uint32_t now,unsigned permit,unsigned count){
 bench_receiver_begin(&receiver,now,permit!=0);
 if(count>sizeof receiver_bytes)count=sizeof receiver_bytes;
 for(unsigned i=0;i<count;i++)bench_receiver_byte(&receiver,receiver_bytes[i]);
 const ReceiverCommand command=bench_receiver_command(&receiver);
 store(io,command.goal);io[3]=command.collective;
 for(unsigned i=0;i<6;i++)io[4+i]=receiver.decoder.ch[i];
 return command.status;
}
EXPORT(bench_defaults) void bench_defaults(void){
 for(unsigned i=0;i<3;i++)store(io+3*i,(Vec){bench_pid_defaults[i].kp,bench_pid_defaults[i].ki,bench_pid_defaults[i].kd});
 io[9]=bench_pid_policy.derivative_tau;io[10]=bench_pid_policy.unwind_tau;
 io[11]=bench_pid_policy.integral_floor;io[12]=bench_pid_policy.integral_band;
}

/* Flight input: gyro, raw accel, target, mag, ten magnetic calibration coefficients,
   nine gains, raw leveling acceleration, six accelerometer calibration coefficients, and optional PID policy. */
EXPORT(bench_flight) void bench_flight(float dt,float base,uint32_t now,uint32_t magnetic_time,unsigned flags){
 const Vec raw_gyro=vec(io),raw=vec(io+3),goal=vec(io+6),mag=vec(io+9);
 const Vec gyro=imu_boot_rate(&boot,raw_gyro);
 const Vec offset=vec(io+34),scale=vec(io+37),accel=accel_calibrate(raw,offset,scale);
 const MagCal cal=magcal(io+12);
 const bool custom=io[40]>=.005f&&io[40]<=.12f&&io[41]>=.04f&&io[41]<=.5f&&
                   io[42]>=0&&io[42]<=1.f&&io[43]>=1.f&&io[43]<=15.f;
 if(custom)policy=(PidPolicy){io[40],io[41],io[42],io[43]};
 for(unsigned i=0;i<3;i++){
  controllers[i].kp=io[22+3*i];controllers[i].ki=io[23+3*i];controllers[i].kd=io[24+3*i];
  controllers[i].policy=custom?&policy:NULL;
 }
 if(flags&1u){
  const Vec level=boot.ready?boot.gravity:accel_calibrate(vec(io+31),offset,scale);
  // Starting from a fixture uses the same zero-relative yaw as the STM32 boot.
  fused=inertial=(Att){.w=1};
  attitude_level(&fused,level);inertial=fused;
  continuity=(AttitudeContinuity){0};have_yaw=false;
  vertical_bias=vertical_acceleration(&fused,level);
 }
 if(flags&3u){aid=(MagAid){0};history.count=0;}
 const AttitudeResult result=flight_attitude_update(&fused,&inertial,&aid,&history,&continuity,gyro,accel,dt,now,
     !(flags&32u),cal,mag,magnetic_time,(flags&4u)!=0,true);
 const bool usable=(result.imu&ATTITUDE_USABLE)!=0;
 const Vec pose=angles(&fused);
 ControlOutput out;
 const Vec rate=usable?attitude_rates(&fused,gyro):(Vec){NAN,NAN,NAN};
 flight_control_update(controllers,goal,pose,rate,dt,base,usable&&(flags&8u),flags&16u,&out);
 angle_difference.kd=controllers[2].kd;
 angle_difference.policy=controllers[2].policy;
 pid(&angle_difference,pose.z,pose.z,!usable?NAN:have_yaw?wrap180(pose.z-previous_yaw)/dt:0,dt,true);
 previous_yaw=pose.z;have_yaw=usable;
 store(io,pose);store(io+3,angles(&inertial));
 io[6]=fused.gravity_norm;io[7]=fused.gravity_cos;io[8]=fused.gravity_weight;
 io[9]=result.mag;io[10]=aid.innovation;io[11]=aid.rate_trim;
 store(io+12,out.requested);store(io+15,out.allocated);
 store(io+18,out.derivative);store(io+21,out.integral);
 unsigned separate_sum=4000;
 for(unsigned i=0;i<4;i++){
  io[24+i]=(float)out.pulses[i];io[28+i]=out.duty[i];
  separate_sum+=(unsigned)(200*out.duty[i]+.5f);
 }
 io[32]=angle_difference.kd*angle_difference.d;
 io[33]=(float)separate_sum;
 io[34]=usable?vertical_imu_input(&fused,raw,accel,raw_gyro):NAN;
 io[35]=vertical_bias;
 io[36]=(float)result.imu;
}
EXPORT(bench_level_vertical_input) float bench_level_vertical_input(float accel_z){
 const Att level={.w=1};
 const Vec raw={0,0,accel_z};
 return vertical_imu_input(&level,raw,raw,(Vec){0});
}
EXPORT(bench_altitude) void bench_altitude(float acceleration,float dt,uint32_t now,float pressure,
                                          uint32_t pressure_time,float target,unsigned enabled,float initial_bias){
 vertical_update(&tracker,acceleration,initial_bias,dt,now,pressure,280,pressure_time);
 const VerticalSample z=vertical_sample(&tracker,now);
 const float command=vertical_hold(&hold,z,target,dt,enabled!=0);
 io[0]=z.height;io[1]=z.rate;io[2]=z.sigma;io[3]=z.reference_pa;io[4]=z.pressure_sigma;
 io[5]=z.age_ms;io[6]=z.flags;io[7]=z.imu_bridges;io[8]=tracker.observer.bias;
 io[9]=command;io[10]=hold.active;
}
EXPORT(bench_relative_height) float bench_relative_height(float pressure,float reference){
 return vertical_relative_height(pressure,reference);
}
EXPORT(bench_calibrated_mag) void bench_calibrated_mag(void){
 store(io,mag_calibrate(magcal(io+3),vec(io)));
}
EXPORT(bench_allocate) void bench_allocate(float base){
 float duty[4];
 const Vec allocated=mix(base,vec(io),duty);
 store(io,allocated);
 for(unsigned i=0;i<4;i++)io[3+i]=duty[i];
}
EXPORT(bench_quantize) void bench_quantize(void){
 unsigned pulses[4];
 pwm_quantize(io,pulses);
 for(unsigned i=0;i<4;i++)io[i]=(float)pulses[i];
}

/* Individual C kernels for diagnostics and the existing numerical tests. */
EXPORT(bench_attitude) void bench_attitude(unsigned action,float dt){
 Att q={io[0],io[1],io[2],io[3],vec(io+4),io[7],io[8],io[9]};
 if(action==0)attitude_level(&q,vec(io+10));
 if(action==1)attitude(&q,vec(io+10),vec(io+13),dt);
 io[0]=q.w;io[1]=q.x;io[2]=q.y;io[3]=q.z;store(io+4,q.bias);
 io[7]=q.gravity_weight;io[8]=q.gravity_norm;io[9]=q.gravity_cos;
 store(io+16,action==2?attitude_rates(&q,vec(io+10)):angles(&q));
}
EXPORT(bench_pid) float bench_pid(unsigned action,float dt,unsigned enabled){
 PID p={.kp=io[0],.ki=io[1],.kd=io[2],.i=io[3],.d=io[4],.error=io[5],.request=io[6],
  .integral_reference=io[7],.integral_weight=io[8],.reference_initialized=io[9]!=0};
 float result=0;
 if(action==0)result=pid(&p,io[10],io[11],io[12],dt,enabled!=0);
 else pid_feedback(&p,io[10],dt,enabled!=0);
 io[3]=p.i;io[4]=p.d;io[5]=p.error;io[6]=p.request;
 io[7]=p.integral_reference;io[8]=p.integral_weight;io[9]=p.reference_initialized;
 return result;
}
EXPORT(bench_observer) unsigned bench_observer(unsigned action,float input,float interval){
 unsigned quality=0;
 if(action==0)vertical_init(&observer,0,0,0);
 if(action==1)vertical_predict(&observer,input,interval);
 if(action==2)quality=vertical_observe(&observer,input,interval);
 io[0]=observer.height;io[1]=observer.velocity;io[2]=observer.bias;
 io[3]=sqrtf(observer.p00);io[4]=sqrtf(observer.pressure_variance);
 return quality;
}
