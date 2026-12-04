#pragma once
#include "core.h"

typedef struct {
 float height,velocity,bias;
 float p00,p01,p02,p11,p12,p22;
 float pressure_variance,previous_height,previous_slope,previous_interval;
 float last_large_residual;
 unsigned large_count,pressure_samples;
 int large_direction;
} VerticalObserver;

typedef enum {VERTICAL_REJECTED,VERTICAL_LIMITED,VERTICAL_ACCEPTED} VerticalObservation;
enum {VERTICAL_REFERENCE=1,VERTICAL_USABLE=2,VERTICAL_PRESSURE=4,VERTICAL_OUTLIER=8,
      VERTICAL_IMU_COAST=16,VERTICAL_IMU_RECOVERY=32};

enum {VERTICAL_HISTORY_SIZE=48,VERTICAL_IMU_BRIDGE_MS=50};
typedef struct {
 VerticalObserver observer;
 float acceleration,dt;
 uint32_t ms;
} VerticalCheckpoint;

typedef struct {
 VerticalObserver observer;
 VerticalCheckpoint history[VERTICAL_HISTORY_SIZE];
 float reference_pa,first_height,last_height;
 uint32_t pressure_ms,accepted_ms,first_ms;
 uint32_t imu_ms,imu_resume_ms,imu_bridges;
 unsigned model,return_samples,history_start,history_count;
 bool imu_missing,imu_recovery,suspended,outlier;
} VerticalTracker;

typedef struct {
 float height,rate,sigma,reference_pa,pressure_sigma;
 uint32_t age_ms,imu_bridges;
 unsigned flags;
} VerticalSample;
typedef struct {float integral;bool active;} AltitudeHold;

float vertical_acceleration(const Att *q,Vec measured_g);
float vertical_imu_input(const Att *q,Vec raw_accel,Vec calibrated_accel,Vec raw_gyro);
void vertical_init(VerticalObserver *v,float height,float velocity,float bias);
void vertical_predict(VerticalObserver *v,float acceleration,float dt);
VerticalObservation vertical_observe(VerticalObserver *v,float height,float interval);
void vertical_update(VerticalTracker *v,float acceleration,float initial_bias,float dt,uint32_t now,
                     float pressure_pa,unsigned model,uint32_t pressure_ms);
VerticalSample vertical_sample(const VerticalTracker *v,uint32_t now);
float vertical_relative_height(float pressure,float reference);
float vertical_hold(AltitudeHold *hold,VerticalSample sample,float target,float dt,bool enabled);
