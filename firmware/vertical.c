#include "vertical.h"
#include <math.h>
#include <string.h>

float vertical_acceleration(const Att *q,Vec a){
 const Vec up=attitude_up(q);
 return (a.x*up.x+a.y*up.y+a.z*up.z-1.f)*9.80665f;
}
float vertical_imu_input(const Att *q,Vec raw,Vec calibrated,Vec gyro){
 // A saturated accelerometer loses force magnitude, a saturated gyro loses the projection angle.
 if(!(fabsf(raw.x)<3.99f&&fabsf(raw.y)<3.99f&&fabsf(raw.z)<3.99f&&
      fabsf(gyro.x)<498.f&&fabsf(gyro.y)<498.f&&fabsf(gyro.z)<498.f))return NAN;
 return vertical_acceleration(q,calibrated);
}
float vertical_relative_height(float pressure,float reference){
 if(!(pressure>0&&reference>0)||!isfinite(pressure)||!isfinite(reference))return NAN;
 return -44330.f*expm1f(.190294957f*log1pf((pressure-reference)/reference));
}

void vertical_init(VerticalObserver *v,float height,float velocity,float bias){
 *v=(VerticalObserver){.height=height,.velocity=velocity,.bias=bias,.p00=.04f,.p11=.09f,.p22=.09f,.pressure_variance=.0036f};
}

void vertical_predict(VerticalObserver *v,float acceleration,float dt){
 const bool measured=isfinite(acceleration);
 const float half=.5f*dt*dt,a=measured?acceleration-v->bias:0;
 v->height+=v->velocity*dt+a*half;
 v->velocity+=a*dt;
 // Symmetric covariance update for [height, vertical speed, accelerometer bias].
 // Without a measurement the bias is decoupled from the constant-velocity prediction.
 const float hb=measured?half:0,vb=measured?dt:0;
 const float h0=v->p00+dt*v->p01-hb*v->p02,h1=v->p01+dt*v->p11-hb*v->p12;
 const float h2=v->p02+dt*v->p12-hb*v->p22,v1=v->p11-vb*v->p12,v2=v->p12-vb*v->p22;
 const float acceleration_noise=measured?.020f:1.2f,bias_walk=.0015f;
 v->p00=h0+dt*h1-hb*h2+acceleration_noise*dt*dt*dt/3.f;
 v->p01=h1-vb*h2+acceleration_noise*half;
 v->p02=h2;v->p11=v1-vb*v2+acceleration_noise*dt;v->p12=v2;v->p22+=bias_walk*dt;
}

static void pressure_noise_update(VerticalObserver *v,float height,float interval){
 if(!(interval>=.03f&&interval<=.25f))v->pressure_samples=0;
 if(v->pressure_samples>=2){
  // Remove the linear height trend before estimating measurement noise.
  const float ratio=interval/v->previous_interval,span=1+ratio;
  const float second=height-v->previous_height-ratio*v->previous_slope;
  const float observed=clampf(second*second/(1+span*span+ratio*ratio),.0036f,.16f);
  const float gain=observed>v->pressure_variance?.25f:.065f;
  v->pressure_variance+=gain*(observed-v->pressure_variance);
 }
 v->previous_slope=height-v->previous_height;
 v->previous_height=height;v->previous_interval=interval;
 if(v->pressure_samples<2)v->pressure_samples++;
}

VerticalObservation vertical_observe(VerticalObserver *v,float height,float interval){
 if(!isfinite(height)){v->large_count=v->pressure_samples=0;return VERTICAL_REJECTED;}
 if(!(interval>0&&interval<=.25f))v->large_count=v->pressure_samples=0;
 const float residual=height-v->height;
 const float limit=clampf(4.f*sqrtf(v->p00+v->pressure_variance),.50f,1.4f);
 if(fabsf(residual)>limit){
  v->pressure_samples=0;
  const int direction=residual>0?1:-1;
  // A sequence of pressure jumps on the same side can still describe unrelated spikes.
  const float tolerance=3*sqrtf(v->pressure_variance)+2*interval;
  if(direction!=v->large_direction||fabsf(residual-v->last_large_residual)>tolerance)
   v->large_count=0;
  v->large_direction=direction;
  v->last_large_residual=residual;
  if(v->large_count<3)v->large_count++;
  if(v->large_count<3)return VERTICAL_REJECTED;
  const float correction=direction*fminf(.3f*limit,.35f);
  v->height+=correction;
  v->last_large_residual-=correction;
  return VERTICAL_LIMITED;
 }
 v->large_count=0;
 pressure_noise_update(v,height,interval);
 const float innovation_variance=v->p00+v->pressure_variance;
 const float kh=v->p00/innovation_variance,kv=v->p01/innovation_variance,kb=v->p02/innovation_variance;
 v->height+=kh*residual;v->velocity+=kv*residual;v->bias+=kb*residual;
 v->p22-=kb*v->p02;v->p12-=kv*v->p02;v->p11-=kv*v->p01;
 v->p02*=1-kh;v->p01*=1-kh;v->p00*=1-kh;
 return VERTICAL_ACCEPTED;
}

static VerticalCheckpoint *checkpoint(VerticalTracker *v,unsigned index){
 return &v->history[(v->history_start+index)%VERTICAL_HISTORY_SIZE];
}

static void save_checkpoint(VerticalTracker *v,uint32_t ms,float acceleration,float dt){
 if(v->history_count==VERTICAL_HISTORY_SIZE){
  v->history_start=(v->history_start+1)%VERTICAL_HISTORY_SIZE;
  v->history_count--;
 }
 *checkpoint(v,v->history_count++)=(VerticalCheckpoint){v->observer,acceleration,dt,ms};
}

static VerticalObservation observe_at(VerticalTracker *v,float height,float interval,uint32_t ms){
 unsigned index=v->history_count;
 while(index&&(int32_t)(ms-checkpoint(v,index-1)->ms)<0)index--;
 if(!index)return VERTICAL_REJECTED;

 VerticalCheckpoint *base=checkpoint(v,index-1);
 v->observer=base->observer;
 float prefix=0;
 if(base->ms!=ms&&index<v->history_count){
  const VerticalCheckpoint *next=checkpoint(v,index);
  prefix=next->dt*(float)(ms-base->ms)/(float)(next->ms-base->ms);
  vertical_predict(&v->observer,next->acceleration,prefix);
 }
 const VerticalObservation result=vertical_observe(&v->observer,height,interval);
 base->ms=ms;base->observer=v->observer;
 // The pressure source advances monotonically. Older checkpoints are no longer needed.
 v->history_start=(v->history_start+index-1)%VERTICAL_HISTORY_SIZE;
 v->history_count-=index-1;
 for(unsigned i=1;i<v->history_count;i++){
  VerticalCheckpoint *next=checkpoint(v,i);
  next->dt-=prefix;
  prefix=0;
  vertical_predict(&v->observer,next->acceleration,next->dt);
  next->observer=v->observer;
 }
 return result;
}

void vertical_update(VerticalTracker *v,float acceleration,float initial_bias,float dt,uint32_t now,
                     float pressure_pa,unsigned model,uint32_t pressure_ms){
 const bool imu_ok=isfinite(acceleration);
 const bool imu_expired=v->reference_pa!=0&&now-v->imu_ms>VERTICAL_IMU_BRIDGE_MS;
 if(imu_expired){
  v->suspended=v->imu_recovery=true;
  v->return_samples=0;
 }
 if(imu_ok){
  if(v->imu_recovery&&(v->imu_missing||imu_expired)){
   v->imu_resume_ms=now;v->return_samples=0;
  }else if(v->imu_missing&&!v->suspended&&v->reference_pa!=0&&now-v->accepted_ms<=3000u)v->imu_bridges++;
  v->imu_ms=now;
 }
 v->imu_missing=!imu_ok;
 const bool good_pressure=pressure_pa>=28000.f&&pressure_pa<=115000.f&&(model==180||model==280||model==5611)&&
                          (int32_t)(now-pressure_ms)>=0;
 if(imu_ok&&good_pressure&&(v->reference_pa==0||v->model!=model)){
  memset(v,0,sizeof *v);
  v->reference_pa=pressure_pa;v->pressure_ms=v->accepted_ms=pressure_ms;v->model=model;v->imu_ms=now;
  vertical_init(&v->observer,0,0,initial_bias);
  save_checkpoint(v,now,acceleration,0);
  return;
 }
 if(v->reference_pa==0)return;
 if(now-v->accepted_ms>3000u)v->suspended=true;
 if(v->suspended)v->history_count=0;
 else{
  vertical_predict(&v->observer,acceleration,dt);
  save_checkpoint(v,now,acceleration,dt);
 }
 if(!good_pressure||model!=v->model||(v->suspended&&!imu_ok)){v->return_samples=0;return;}
 if(v->imu_recovery&&(int32_t)(pressure_ms-v->imu_resume_ms)<0)return;
 if((int32_t)(pressure_ms-v->pressure_ms)<=0)return;
 const uint32_t interval=pressure_ms-v->pressure_ms;
 v->pressure_ms=pressure_ms;
 const float height=vertical_relative_height(pressure_pa,v->reference_pa);
 if(v->suspended){
  // After a long gap, verify new pressure motion before re-seeding position and speed.
  if(!v->return_samples||interval>300u||fabsf(height-v->last_height)>.20f+.004f*interval){
   v->first_height=height;v->first_ms=pressure_ms;v->return_samples=1;
  }else if(++v->return_samples==3){
   const float speed=clampf((height-v->first_height)*1000.f/(pressure_ms-v->first_ms),-4.f,4.f);
   const float pressure_variance=v->observer.pressure_variance;
   vertical_init(&v->observer,height+speed*.001f*(now-pressure_ms),speed,v->observer.bias);
   v->observer.pressure_variance=pressure_variance;
   v->accepted_ms=pressure_ms;v->return_samples=0;v->suspended=v->imu_recovery=v->outlier=false;
   save_checkpoint(v,now,acceleration,0);
  }
  v->last_height=height;
  return;
 }
 v->outlier=observe_at(v,height,.001f*interval,pressure_ms)!=VERTICAL_ACCEPTED;
 if(!v->outlier)v->accepted_ms=pressure_ms;
}

VerticalSample vertical_sample(const VerticalTracker *v,uint32_t now){
 if(v->reference_pa==0)return (VerticalSample){0};
 const uint32_t age=now-v->accepted_ms;
 const bool usable=!v->suspended&&age<=3000u&&now-v->imu_ms<=VERTICAL_IMU_BRIDGE_MS;
 const unsigned flags=VERTICAL_REFERENCE|(usable?VERTICAL_USABLE:0u)|
                      (usable&&age<=350u?VERTICAL_PRESSURE:0u)|(v->outlier?VERTICAL_OUTLIER:0u)|
                      (usable&&v->imu_missing?VERTICAL_IMU_COAST:0u)|(v->imu_recovery?VERTICAL_IMU_RECOVERY:0u);
 return (VerticalSample){.height=v->observer.height,.rate=v->observer.velocity,.sigma=sqrtf(v->observer.p00),
  .reference_pa=v->reference_pa,.pressure_sigma=sqrtf(v->observer.pressure_variance),.age_ms=age,
  .imu_bridges=v->imu_bridges,.flags=flags};
}

float vertical_hold(AltitudeHold *hold,VerticalSample sample,float target,float dt,bool enabled){
 hold->active=enabled&&(sample.flags&VERTICAL_USABLE);
 if(!hold->active){hold->integral=0;return 0;}
 const float error=target-sample.height,pd=2*error-2.02f*sample.rate;
 const float change=.92f*error*clampf(1-fabsf(sample.rate)/.7f,0,1)*dt;
 const float demand=pd+hold->integral;
 if(sample.age_ms<220u&&!(sample.flags&(VERTICAL_OUTLIER|VERTICAL_IMU_COAST))&&
    (fabsf(demand)<4||demand*change<0))hold->integral=clampf(hold->integral+change,-1.05f,1.05f);
 return clampf(pd+hold->integral,-4,4);
}
