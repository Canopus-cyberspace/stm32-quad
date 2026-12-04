#pragma once
#include <stdbool.h>
#include <stdint.h>

#define DEG 0.017453292519943295f
typedef struct { float x,y,z; } Vec;
typedef struct {
 Vec gravity,gyro,first_gravity;
 uint32_t first_ms,last_ms;
 unsigned samples;
 bool ready;
} ImuBoot;
typedef struct { float w,x,y,z; Vec bias; float gravity_weight,gravity_norm,gravity_cos; } Att;
typedef struct { Vec offset,scale; float field; Vec coupling; } MagCal; // XY, XZ, YZ
typedef struct {
 float reference,vertical,reference_norm,innovation,last_good_error,rate_trim,recovery_error;
 uint32_t stamp,alignment_start;
 unsigned clean,quality,recovery_samples;
 bool initialized,observed,gap,recovering,aligning;
} MagAid;
enum {MAG_POSE_HISTORY=16};
typedef struct {Att attitude;uint32_t stamp;} MagPose;
typedef struct {MagPose entries[MAG_POSE_HISTORY];unsigned next,count;} MagHistory;
enum {ATTITUDE_USABLE=1,ATTITUDE_WAITING=2,ATTITUDE_RELEVELED=4};
typedef struct {
 ImuBoot stable;
 uint32_t last_ms;
 bool seen,missed,waiting;
} AttitudeContinuity;
typedef struct {unsigned mag,imu;} AttitudeResult;
typedef struct {float derivative_tau,unwind_tau,integral_floor,integral_band;} PidPolicy;
typedef struct {
 float kp,ki,kd,i,d,error,request,integral_reference,integral_weight;
 bool reference_initialized;
 const PidPolicy *policy;
} PID;
typedef struct {
 Vec requested,allocated,derivative,integral;
 float duty[4];
 unsigned pulses[4];
} ControlOutput;
extern const PID bench_pid_defaults[3];
extern const PidPolicy bench_pid_policy;
typedef struct { uint8_t buf[25],n,flags; uint16_t ch[16]; } SBus;
enum { BENCH_RX_READY=1, BENCH_RX_ARMED=2, BENCH_RX_LOW_CONFIRMED=4, BENCH_RX_FAULT=8 };
typedef struct {
 SBus decoder;
 uint32_t now,last_good;
 uint8_t good_frames,low_frames,high_frames;
 bool permit,armed,fault,confirmed_this_tick;
} BenchReceiver;
typedef struct {Vec goal;float collective;unsigned status;} ReceiverCommand;
float clampf(float v,float lo,float hi);
float wrap180(float x);
Vec accel_calibrate(Vec raw,Vec offset,Vec scale);
bool imu_boot_update(ImuBoot *boot,Vec accel,Vec gyro,uint32_t now,bool valid);
Vec imu_boot_rate(const ImuBoot *boot,Vec gyro);
void attitude(Att *q, Vec g_dps, Vec a_g, float dt);
void attitude_level(Att *q,Vec accel);
Vec angles(const Att *q);
Vec attitude_up(const Att *q);
Vec attitude_rates(const Att *q,Vec body_rate);
bool mag_cal_valid(MagCal cal);
bool mag_parse_cal(const char *line,MagCal *cal);
Vec mag_calibrate(MagCal cal,Vec raw);
void mag_predict(Att *q,const MagAid *aid,float dt);
unsigned mag_correct(Att *q,MagAid *aid,MagCal cal,Vec raw,uint32_t stamp,bool valid,bool permit_recovery);
void mag_remember(MagHistory *history,const Att *q,uint32_t stamp);
unsigned mag_correct_timed(Att *q,MagAid *aid,const MagHistory *history,MagCal cal,Vec raw,
                           uint32_t stamp,bool valid,bool permit_recovery);
AttitudeResult flight_attitude_update(Att *q,Att *inertial,MagAid *aid,MagHistory *history,
                                      AttitudeContinuity *continuity,Vec gyro,Vec accel,float dt,uint32_t now,
                                      bool imu_valid,MagCal cal,Vec mag,uint32_t mag_stamp,bool mag_valid,bool allow_relock);
float pid(PID *p,float target,float measured,float rate,float dt,bool circular);
void pid_feedback(PID *p,float allocated,float dt,bool enabled);
bool sbus_byte(SBus *s,uint8_t b);
void bench_receiver_begin(BenchReceiver *receiver,uint32_t now,bool permit);
void bench_receiver_byte(BenchReceiver *receiver,uint8_t byte);
ReceiverCommand bench_receiver_command(const BenchReceiver *receiver);
Vec mix(float base,Vec u,float *out);
void pwm_quantize(const float duty[4],unsigned pulses[4]);
void flight_control_update(PID pid_axes[3],Vec goal,Vec pose,Vec rates,float dt,float base,
                           bool enabled,bool shape_integral,ControlOutput *output);
bool bench_transport_allowed(const char *line,bool ble,bool write_jumper);
