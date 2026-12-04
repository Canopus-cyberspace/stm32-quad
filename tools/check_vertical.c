#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "vertical.h"

static float pressure_for_height(float height){
 return 101325.f*powf(1-height/44330.f,1.f/.190294957f);
}

static float travel(float seconds){return 1.2f*(1-cosf(1.4f*seconds));}

static void check_imu_outage(void){
 VerticalObserver coast,measured;
 vertical_init(&coast,2,.4f,.3f);measured=coast;
 vertical_predict(&coast,NAN,.04f);
 vertical_predict(&measured,.3f,.04f);
 assert(fabsf(coast.height-2.016f)<1e-6f&&coast.velocity==.4f&&coast.bias==.3f);
 assert(coast.p11>measured.p11+.04f&&coast.p12==0);

 VerticalTracker v={0};
 const uint32_t epoch=UINT32_MAX-25u;
 vertical_update(&v,0,0,.005f,epoch,101325,280,epoch);
 for(unsigned ms=5;ms<=40;ms+=5){
  vertical_update(&v,NAN,0,.005f,epoch+ms,101325,280,epoch);
  assert(vertical_sample(&v,epoch+ms).flags==23);
 }
 vertical_update(&v,0,0,.005f,epoch+45,101325,280,epoch);
 assert(vertical_sample(&v,epoch+45).flags==7&&v.imu_bridges==1);
 for(unsigned ms=50;ms<=95;ms+=5){
  vertical_update(&v,NAN,0,.005f,epoch+ms,101325,280,epoch);
  assert(vertical_sample(&v,epoch+ms).flags==23);
 }
 vertical_update(&v,NAN,0,.005f,epoch+100,101325,280,epoch);
 assert(vertical_sample(&v,epoch+100).flags==33&&v.history_count==0);

 // A pressure sample captured during the outage cannot count toward recovery.
 uint32_t pressure_stamp=epoch+95;
 for(unsigned ms=105;ms<=320;ms+=5){
  if(ms==120||ms==220||ms==320)pressure_stamp=epoch+ms;
  vertical_update(&v,0,0,.005f,epoch+ms,pressure_for_height(1),280,pressure_stamp);
  if(ms<320)assert(vertical_sample(&v,epoch+ms).flags==33);
 }
 const VerticalSample restored=vertical_sample(&v,epoch+320);
 assert(restored.flags==7&&restored.imu_bridges==1&&fabsf(restored.height-1)<.01f);
}

static void check_delayed_pressure(void){
 VerticalTracker aligned={0},arrival={0};
 const uint32_t epoch=UINT32_MAX-749u;
 unsigned capture=103,period=90,count=0;
 float aligned_sq=0,arrival_sq=0;
 vertical_update(&aligned,0,0,.005f,epoch,101325,280,epoch);
 vertical_update(&arrival,0,0,.005f,epoch,101325,280,epoch);
 for(unsigned t=5;t<=12000;t+=5){
  uint32_t stamp=epoch+t,source=0;
  float pressure=0;
  if(t>=capture+117){
   source=epoch+capture;
   pressure=pressure_for_height(travel(capture*.001f));
   capture+=period;period=200-period;
  }
  const float accel=2.352f*cosf(1.4f*(.001f*t-.0025f))+.12f;
  vertical_update(&aligned,accel,0,.005f,stamp,pressure,280,source);
  vertical_update(&arrival,accel,0,.005f,stamp,pressure,280,stamp);
  if(t>=1000){
   const float a=aligned.observer.height-travel(t*.001f),b=arrival.observer.height-travel(t*.001f);
   aligned_sq+=a*a;arrival_sq+=b*b;count++;
  }
 }
 const float aligned_rms=sqrtf(aligned_sq/count),arrival_rms=sqrtf(arrival_sq/count);
 assert(aligned_rms<.03f&&aligned_rms<.25f*arrival_rms);
 printf("117 ms pressure delay with tick wrap, height RMS %.3f to %.3f m\n",arrival_rms,aligned_rms);

 // A newer sample can still be too old to fall within the IMU history.
 VerticalTracker stale={0};
 vertical_update(&stale,0,0,.005f,0,101325,280,0);
 for(uint32_t t=5;t<=400;t+=5)vertical_update(&stale,0,0,.005f,t,0,0,0);
 vertical_update(&stale,0,0,.005f,405,pressure_for_height(.2f),280,100);
 assert(stale.accepted_ms==0&&stale.outlier&&stale.observer.height==0);
}

static void replay(void){
 VerticalObserver observer;
 vertical_init(&observer,0,0,0);
 float dt,acceleration,height,interval;
 int has_height;
 while(scanf("%f %f %d %f %f",&dt,&acceleration,&has_height,&height,&interval)==5){
  vertical_predict(&observer,acceleration,dt);
  const int observation=has_height?(int)vertical_observe(&observer,height,interval):-1;
  printf("%.8f %.8f %.8f %.8f %.8f %d\n",observer.height,observer.velocity,observer.bias,
   sqrtf(observer.p00),sqrtf(observer.pressure_variance),observation);
 }
}

int main(int argc,char **argv){
 VerticalObserver spikes;
 vertical_init(&spikes,0,0,0);
 assert(vertical_observe(&spikes,2,.1f)==VERTICAL_REJECTED);
 assert(vertical_observe(&spikes,3,.1f)==VERTICAL_REJECTED);
 assert(vertical_observe(&spikes,4,.1f)==VERTICAL_REJECTED&&spikes.height==0);
 assert(vertical_observe(&spikes,2,.1f)==VERTICAL_REJECTED);
 assert(vertical_observe(&spikes,2.04f,.1f)==VERTICAL_REJECTED);
 assert(vertical_observe(&spikes,2.01f,.1f)==VERTICAL_LIMITED&&spikes.height>.2f);
 const float corrected=spikes.height;
 assert(vertical_observe(&spikes,2.02f,.1f)==VERTICAL_LIMITED&&spikes.height>corrected);
 if(argc==2&&!strcmp(argv[1],"--replay")){replay();return 0;}
 Att q={.w=1};
 const Vec tilted={.32f,.16f,sqrtf(1-.32f*.32f-.16f*.16f)};
 attitude_level(&q,tilted);
 assert(fabsf(vertical_acceleration(&q,tilted))<.00001f);
 const Vec accelerated={tilted.x*1.2f,tilted.y*1.2f,tilted.z*1.2f};
 assert(fabsf(vertical_acceleration(&q,accelerated)-1.96133f)<.00002f);
 const Vec offset={.075f,-.041f,.09f},scale={.94f,1.07f,.97f};
 const Vec body_raw={accelerated.x/scale.x+offset.x,accelerated.y/scale.y+offset.y,accelerated.z/scale.z+offset.z};
 const Vec body_cal=accel_calibrate(body_raw,offset,scale);
 assert(fabsf(vertical_imu_input(&q,body_raw,body_cal,(Vec){35,-20,0})-1.96133f)<.00002f);
 assert(isnan(vertical_imu_input(&q,(Vec){-4,0,0},body_cal,(Vec){0})));
 assert(isnan(vertical_imu_input(&q,body_raw,body_cal,(Vec){0,498,0})));
 assert(isnan(vertical_imu_input(&q,body_raw,body_cal,(Vec){NAN,0,0})));

 VerticalTracker tracker={0};
 vertical_update(&tracker,NAN,0,.005f,100,101325,280,100);
 assert(vertical_sample(&tracker,100).flags==0);
 vertical_update(&tracker,0,0,.005f,105,101325,280,100);
 assert(vertical_sample(&tracker,105).flags==7);
 for(uint32_t ms=110;ms<=800;ms+=5)vertical_update(&tracker,0,0,.005f,ms,101325,280,100);
 assert(vertical_sample(&tracker,800).flags==3&&vertical_sample(&tracker,800).age_ms==700);
 vertical_update(&tracker,0,0,.005f,805,pressure_for_height(5),280,805);
 assert(vertical_sample(&tracker,805).flags==11&&fabsf(tracker.observer.height)<.001f);
 for(uint32_t ms=810;ms<=3110;ms+=5)vertical_update(&tracker,0,0,.005f,ms,0,0,0);
 assert(!(vertical_sample(&tracker,3110).flags&VERTICAL_USABLE));
 for(uint32_t ms=3115;ms<=3400;ms+=5){
  vertical_update(&tracker,0,0,.005f,ms,ms>=3200?pressure_for_height(3):0,280,ms/100*100);
  if(ms<3400)assert(!(vertical_sample(&tracker,ms).flags&VERTICAL_USABLE));
 }
 assert(vertical_sample(&tracker,3400).flags==7&&fabsf(tracker.observer.height-3.f)<.006f);
 vertical_update(&tracker,NAN,0,.005f,3405,pressure_for_height(3),280,3400);
 assert(vertical_sample(&tracker,3405).flags==23);
 vertical_update(&tracker,0,0,.005f,3410,pressure_for_height(3),280,3400);
 assert(vertical_sample(&tracker,3410).flags==7&&tracker.imu_bridges==1);
 vertical_update(&tracker,0,0,.005f,3500,100800,180,3500);
 assert(vertical_sample(&tracker,3500).flags==7&&vertical_sample(&tracker,3500).reference_pa==100800);
 check_delayed_pressure();
 check_imu_outage();
 puts("Passed: vertical projection, delayed pressure, spikes, short IMU gaps, long-gap recovery and barometer changes.");
}
