#include "core.h"
#include "pid_profile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
const PID bench_pid_defaults[3]={BENCH_PID_ROLL,BENCH_PID_PITCH,BENCH_PID_YAW};
const PidPolicy bench_pid_policy=BENCH_PID_POLICY;
float clampf(float v,float lo,float hi){return v<lo?lo:v>hi?hi:v;}
float wrap180(float x){return x>180 ? x-360 : x< -180 ? x+360 : x;}
static float norm_squared(Vec v){return v.x*v.x+v.y*v.y+v.z*v.z;}
static Vec difference(Vec a,Vec b){return (Vec){a.x-b.x,a.y-b.y,a.z-b.z};}
Vec imu_boot_rate(const ImuBoot *boot,Vec gyro){
 return boot->ready?difference(gyro,boot->gyro):gyro;
}
static bool stationary_update(ImuBoot *boot,Vec accel,Vec gyro,uint32_t now,bool valid,
                              unsigned min_samples,uint32_t min_span){
 if(boot->ready)return false;
 const float gravity2=norm_squared(accel);
 if(!valid||!(gravity2>.80f&&gravity2<1.22f&&fabsf(gyro.x)+fabsf(gyro.y)+fabsf(gyro.z)<7.f)){
  *boot=(ImuBoot){0};
  return false;
 }
 if(boot->samples){
  const int32_t gap=(int32_t)(now-boot->last_ms);
  if(gap<3)return false;
  if(gap>15)*boot=(ImuBoot){0};
 }
 if(!boot->samples){
  *boot=(ImuBoot){.gravity=accel,.gyro=gyro,.first_gravity=accel,.first_ms=now,.last_ms=now,.samples=1};
  return false;
 }
 const Vec accel_delta=difference(accel,boot->gravity),gyro_delta=difference(gyro,boot->gyro);
 // Check against both the moving mean and the start of the window to catch creeping tilt.
 if(norm_squared(accel_delta)>=.003025f||norm_squared(difference(accel,boot->first_gravity))>=.003025f||
    norm_squared(gyro_delta)>2.25f){
  *boot=(ImuBoot){0};
  return false;
 }
 const float weight=1.f/++boot->samples;
 boot->gravity.x+=weight*accel_delta.x;boot->gravity.y+=weight*accel_delta.y;boot->gravity.z+=weight*accel_delta.z;
 boot->gyro.x+=weight*gyro_delta.x;boot->gyro.y+=weight*gyro_delta.y;boot->gyro.z+=weight*gyro_delta.z;
 boot->last_ms=now;
 boot->ready=boot->samples>=min_samples&&now-boot->first_ms>=min_span;
 return boot->ready;
}
bool imu_boot_update(ImuBoot *boot,Vec accel,Vec gyro,uint32_t now,bool valid){
 return stationary_update(boot,accel,gyro,now,valid,200,995);
}
static void normalize(Att *q){
 const float inv=1/sqrtf(q->w*q->w+q->x*q->x+q->y*q->y+q->z*q->z);
 q->w*=inv; q->x*=inv; q->y*=inv; q->z*=inv;
}
static void integrate(Att *q,Vec g,float dt){
 const float w=q->w,x=q->x,y=q->y,z=q->z;
 const float k=.5f*dt;
 q->w=w+k*(-x*g.x-y*g.y-z*g.z); q->x=x+k*(w*g.x+y*g.z-z*g.y);
 q->y=y+k*(w*g.y+z*g.x-x*g.z); q->z=z+k*(w*g.z+x*g.y-y*g.x);
 normalize(q);
}
Vec attitude_up(const Att *q){
 const float w=q->w,x=q->x,y=q->y,z=q->z;
 return (Vec){2*(x*z-w*y),2*(w*x+y*z),1-2*(x*x+y*y)};
}
Vec attitude_rates(const Att *q,Vec g){
 const Vec up=attitude_up(q);
 const float cp2=up.y*up.y+up.z*up.z;
 if(cp2<=.01f)return (Vec){g.x,0,0};
 const float cp=sqrtf(cp2),weight=clampf((cp-.1f)/.2f,0,1);
 // Fade out the coupled Euler rates as pitch approaches the singularity.
 const float yaw=weight*(up.y*g.y+up.z*g.z)/cp2;
 return (Vec){g.x-up.x*yaw,weight*(up.z*g.y-up.y*g.z)/cp,yaw};
}
void attitude(Att *q,Vec g,Vec a,float dt){
 integrate(q,(Vec){g.x*DEG+q->bias.x,g.y*DEG+q->bias.y,g.z*DEG+q->bias.z},dt);
 const float n=sqrtf(a.x*a.x+a.y*a.y+a.z*a.z);
 q->gravity_norm=n;
 if(!(n>.01f)){q->gravity_weight=0;q->gravity_cos=1;return;}
 const Vec up=attitude_up(q);
 a=(Vec){a.x/n,a.y/n,a.z/n};
 const float alignment=clampf(a.x*up.x+a.y*up.y+a.z*up.z,-1,1);
 q->gravity_cos=alignment;
 const float magnitude=clampf((.18f-fabsf(n-1))/.12f,0,1);
 // Full weight inside 4 degrees; no correction beyond 12 degrees.
 const float direction=clampf((alignment-.9781476f)/.01941645f,0,1);
 const float trust=magnitude*direction;
 if(trust<q->gravity_weight)q->gravity_weight=trust;
 else q->gravity_weight+=dt/(.22f+dt)*(trust-q->gravity_weight);
 if(q->gravity_weight<=0)return;
 const Vec e={a.y*up.z-a.z*up.y,a.z*up.x-a.x*up.z,a.x*up.y-a.y*up.x};
 const float ki=.04f*q->gravity_weight*q->gravity_weight*dt,kp=2.4f*q->gravity_weight;
 q->bias.x=clampf(q->bias.x+ki*e.x,-.14f,.14f);
 q->bias.y=clampf(q->bias.y+ki*e.y,-.14f,.14f);
 q->bias.z=clampf(q->bias.z+ki*e.z,-.14f,.14f);
 integrate(q,(Vec){kp*e.x,kp*e.y,kp*e.z},dt);
}
void attitude_level(Att *q,Vec a){
 const float r=.5f*atan2f(a.y,a.z),p=.5f*atan2f(-a.x,sqrtf(a.y*a.y+a.z*a.z));
 const float y=.5f*angles(q).z*DEG;
 const float cr=cosf(r),sr=sinf(r),cp=cosf(p),sp=sinf(p),cy=cosf(y),sy=sinf(y);
 *q=(Att){.w=cr*cp*cy+sr*sp*sy,.x=sr*cp*cy-cr*sp*sy,
          .y=cr*sp*cy+sr*cp*sy,.z=cr*cp*sy-sr*sp*cy,
          .gravity_weight=1,.gravity_norm=1,.gravity_cos=1};
}
Vec angles(const Att*q){
 const float w=q->w,x=q->x,y=q->y,z=q->z;
 return (Vec){atan2f(2*(w*x+y*z),1-2*(x*x+y*y))/DEG,
 asinf(clampf(2*(w*y-z*x),-1,1))/DEG,atan2f(2*(w*z+x*y),1-2*(y*y+z*z))/DEG};
}
static bool positive_definite(Vec diagonal,Vec cross){
 const float a=diagonal.x,b=diagonal.y,c=diagonal.z,d=cross.x,e=cross.y,f=cross.z;
 return a>0&&a*b-d*d>0&&a*b*c+2*d*e*f-a*f*f-b*e*e-c*d*d>0;
}
bool mag_cal_valid(MagCal cal){
 if(!(cal.field>=15.f&&cal.field<=115.f&&fabsf(cal.offset.x)<=145.f&&
      fabsf(cal.offset.y)<=145.f&&fabsf(cal.offset.z)<=145.f))return false;
 const Vec s=cal.scale,m=cal.coupling;
 if(!(s.x>=.35f&&s.x<=3.f&&s.y>=.35f&&s.y<=3.f&&s.z>=.35f&&s.z<=3.f&&
      fabsf(m.x)<1.4f&&fabsf(m.y)<1.4f&&fabsf(m.z)<1.4f))return false;
 // Bound all principal gains, allowing for rounding in the serial representation.
 const float lo=.34995f,hi=3.00005f;
 return positive_definite((Vec){s.x-lo,s.y-lo,s.z-lo},m)&&
        positive_definite((Vec){hi-s.x,hi-s.y,hi-s.z},(Vec){-m.x,-m.y,-m.z});
}
bool mag_parse_cal(const char *line,MagCal *cal){
 MagCal m={0};int end=0;char excess;
 if(strcmp(line,"M,0")){
  if(sscanf(line,"M,%f,%f,%f,%f,%f,%f,%f%n",&m.offset.x,&m.offset.y,&m.offset.z,
    &m.scale.x,&m.scale.y,&m.scale.z,&m.field,&end)!=7)return false;
  if(line[end]&&sscanf(line+end,",%f,%f,%f%c",&m.coupling.x,&m.coupling.y,&m.coupling.z,&excess)!=3)return false;
  if(!mag_cal_valid(m))return false;
 }
 *cal=m;return true;
}
Vec mag_calibrate(MagCal cal,Vec raw){
 const float x=raw.x-cal.offset.x,y=raw.y-cal.offset.y,z=raw.z-cal.offset.z;
 const Vec s=cal.scale,m=cal.coupling;
 return (Vec){s.x*x+m.x*y+m.y*z,m.x*x+s.y*y+m.z*z,m.y*x+m.z*y+s.z*z};
}
Vec accel_calibrate(Vec raw,Vec offset,Vec scale){
 return (Vec){(raw.x-offset.x)*scale.x,(raw.y-offset.y)*scale.y,(raw.z-offset.z)*scale.z};
}
static void rotate_yaw(Att *q,float degrees){
 const float w=q->w,x=q->x,y=q->y,z=q->z;
 const float a=.5f*DEG*degrees,c=cosf(a),s=sinf(a);
 // Left multiplication rotates about world vertical, preserving roll and pitch.
 q->w=c*w-s*z;q->x=c*x-s*y;q->y=c*y+s*x;q->z=c*z+s*w;
}
void mag_predict(Att *q,const MagAid *aid,float dt){
 if(aid->rate_trim!=0)rotate_yaw(q,aid->rate_trim*dt);
}
static unsigned mag_correct_at(Att *q,const Att *observed,MagAid *aid,MagCal cal,Vec raw,uint32_t stamp,
                               bool valid,bool permit_recovery){
 if(!cal.field)return 0;
 if(!valid){
  aid->clean=aid->quality=aid->recovery_samples=0;
  aid->gap=aid->initialized;aid->recovering=aid->aligning=false;
  return 1u|(aid->initialized?2u:0u);
 }
 if(!permit_recovery&&aid->recovering){aid->recovering=false;aid->recovery_samples=0;aid->quality=8;}
 if(!aid->observed||(int32_t)(stamp-aid->stamp)>0){
  const uint32_t interval=stamp-aid->stamp;
  const float dt=aid->observed?clampf((float)interval*.001f,.01f,.12f):0;
  const bool long_gap=permit_recovery&&aid->gap&&interval>=3000;
  aid->gap=false;
  aid->stamp=stamp;aid->observed=true;aid->quality=8;aid->innovation=0;
  const Vec m=mag_calibrate(cal,raw);
  const float norm=sqrtf(m.x*m.x+m.y*m.y+m.z*m.z);
  const float w=observed->w,x=observed->x,y=observed->y,z=observed->z;
  // Rotate body magnetic field into world coordinates before comparing azimuth.
  const Vec u={2*(y*m.z-z*m.y),2*(z*m.x-x*m.z),2*(x*m.y-y*m.x)};
  const float hx=m.x+w*u.x+y*u.z-z*u.y,hy=m.y+w*u.y+z*u.x-x*u.z;
  if(norm>=.70f*cal.field&&norm<=1.30f*cal.field&&hx*hx+hy*hy>=.029f*cal.field*cal.field){
   const float azimuth=atan2f(hy,hx)/DEG,vertical=(m.z+w*u.z+x*u.y-y*u.x)/norm;
   if(!aid->initialized){
    aid->reference=azimuth;aid->vertical=vertical;aid->reference_norm=norm;aid->initialized=true;aid->clean=3;
   }
   aid->innovation=wrap180(aid->reference-azimuth);
   const bool plausible=fabsf(vertical-aid->vertical)<=.18f&&fabsf(aid->innovation)<=55.f;
   const bool continuous=fabsf(wrap180(aid->innovation-aid->last_good_error))<=12.f;
   if(long_gap&&plausible&&!continuous&&fabsf(aid->innovation)<=12.f+.003f*interval)aid->recovering=true;
   if(aid->recovering){
    const bool steady=!aid->recovery_samples||fabsf(wrap180(aid->innovation-aid->recovery_error))<=3.f;
    if(plausible&&steady&&observed->gravity_weight>=.35f&&observed->gravity_cos>=.99f&&fabsf(vertical-aid->vertical)<=.08f&&
       fabsf(norm-aid->reference_norm)<=.12f*aid->reference_norm){
     aid->recovery_error=aid->innovation;aid->quality=16;
     if(aid->recovery_samples<8)aid->recovery_samples++;
     if(aid->recovery_samples==8){
      rotate_yaw(q,clampf(1.7f*aid->innovation,-4.f,4.f)*dt);
      aid->quality|=4;
      if(fabsf(aid->innovation)<=3.f){
       aid->recovering=false;aid->recovery_samples=0;aid->clean=3;
       aid->aligning=true;aid->alignment_start=stamp;
       aid->last_good_error=aid->innovation;aid->quality=4;
      }
     }
    }
   }else if(plausible&&continuous){
    if(aid->clean==2&&fabsf(aid->innovation)>1.f){
     aid->aligning=true;aid->alignment_start=stamp;
    }
    if(aid->clean<3)aid->clean++;
    aid->quality=0;
    if(aid->clean==3){
     aid->last_good_error=aid->innovation;aid->quality=4;
     // Clear accumulated heading error before learning rate from a returning compass.
     // The timeout lets integral learning resume when the gyro bias itself has changed.
     if(aid->aligning&&(fabsf(aid->innovation)<=1.f||stamp-aid->alignment_start>=3500u))aid->aligning=false;
     if(!aid->aligning)aid->rate_trim=clampf(aid->rate_trim+.22f*aid->innovation*dt,-4.f,4.f);
     const float gain=aid->aligning?1.7f:1.05f;
     rotate_yaw(q,clampf(gain*aid->innovation,-12.f,12.f)*dt);
    }
   }
  }
  if(aid->quality==8){aid->clean=aid->recovery_samples=0;aid->recovering=aid->aligning=false;}
 }
 return 1u|(aid->initialized?2u:0u)|aid->quality|(aid->aligning?32u:0u);
}
unsigned mag_correct(Att *q,MagAid *aid,MagCal cal,Vec raw,uint32_t stamp,bool valid,bool permit_recovery){
 return mag_correct_at(q,q,aid,cal,raw,stamp,valid,permit_recovery);
}

static const MagPose *mag_pose_back(const MagHistory *history,unsigned steps){
 return &history->entries[(history->next+MAG_POSE_HISTORY-1-steps)%MAG_POSE_HISTORY];
}
void mag_remember(MagHistory *history,const Att *q,uint32_t stamp){
 if(history->count&&stamp==mag_pose_back(history,0)->stamp){
  history->entries[(history->next+MAG_POSE_HISTORY-1)%MAG_POSE_HISTORY].attitude=*q;
  return;
 }
 history->entries[history->next]=(MagPose){*q,stamp};
 history->next=(history->next+1)%MAG_POSE_HISTORY;
 if(history->count<MAG_POSE_HISTORY)history->count++;
}
static bool mag_pose_at(const MagHistory *history,uint32_t stamp,Att *result){
 const MagPose *after=NULL;
 for(unsigned i=0;i<history->count;i++){
  const MagPose *before=mag_pose_back(history,i);
  const int32_t offset=(int32_t)(stamp-before->stamp);
  if(offset<0){after=before;continue;}
  *result=before->attitude;
  if(offset==0)return true;
  if(!after||after->stamp-before->stamp>20u)return false;
  const Att *q=&after->attitude;
  const float fraction=(float)offset/(float)(after->stamp-before->stamp);
  result->w+=fraction*(q->w-result->w);result->x+=fraction*(q->x-result->x);
  result->y+=fraction*(q->y-result->y);result->z+=fraction*(q->z-result->z);
  normalize(result);
  result->gravity_weight=fminf(result->gravity_weight,q->gravity_weight);
  result->gravity_cos=fminf(result->gravity_cos,q->gravity_cos);
  return true;
 }
 return false;
}
unsigned mag_correct_timed(Att *q,MagAid *aid,const MagHistory *history,MagCal cal,Vec raw,
                           uint32_t stamp,bool valid,bool permit_recovery){
 if(cal.field&&valid&&(!aid->observed||(int32_t)(stamp-aid->stamp)>0)){
  Att measured;
  const bool found=mag_pose_at(history,stamp,&measured);
  return mag_correct_at(q,&measured,aid,cal,raw,stamp,found,permit_recovery);
 }
 return mag_correct(q,aid,cal,raw,stamp,valid,permit_recovery);
}
static unsigned pause_magnetic(Att *q,MagAid *aid,MagHistory *history,MagCal cal,uint32_t now){
 history->count=0;
 return mag_correct(q,aid,cal,(Vec){0},now,false,false);
}
AttitudeResult flight_attitude_update(Att *q,Att *inertial,MagAid *aid,MagHistory *history,
                                      AttitudeContinuity *imu,Vec gyro,Vec accel,float dt,uint32_t now,
                                      bool imu_valid,MagCal cal,Vec mag,uint32_t mag_stamp,bool mag_valid,bool allow_relock){
 AttitudeResult result={0};
 const int32_t elapsed=imu->seen?(int32_t)(now-imu->last_ms):0;
 if(elapsed>50)imu->waiting=true;
 if(!imu_valid){
  imu->missed=true;
  imu->stable=(ImuBoot){0};
  result.imu=imu->waiting?ATTITUDE_WAITING:0;
  result.mag=pause_magnetic(q,aid,history,cal,now);
  return result;
 }
 const bool returning=imu->missed||elapsed>15;
 if(returning){
  result.mag=pause_magnetic(q,aid,history,cal,now);
  // The returning rate describes only the latest sample interval.
  dt=fminf(dt,.005f);
  const Vec up=attitude_up(q);
  const float n2=norm_squared(accel);
  const float alignment=accel.x*up.x+accel.y*up.y+accel.z*up.z;
  if(n2>.88f&&n2<1.13f&&norm_squared(gyro)<9.f&&alignment<.9781476f*sqrtf(n2))
   imu->waiting=true;
 }
 imu->seen=true;imu->missed=false;imu->last_ms=now;
 if(imu->waiting){
  const float n2=norm_squared(accel);
  const bool quiet=n2>.88f&&n2<1.13f&&norm_squared(gyro)<9.f;
  if(!stationary_update(&imu->stable,accel,gyro,now,quiet,21,100)){
   result.imu=ATTITUDE_WAITING;
   result.mag=pause_magnetic(q,aid,history,cal,now);
   return result;
  }
  // Reset tilt with fresh gravity while keeping each estimator's relative yaw.
  attitude_level(q,imu->stable.gravity);
  attitude_level(inertial,imu->stable.gravity);
  imu->waiting=false;imu->stable=(ImuBoot){0};
  result.imu=ATTITUDE_RELEVELED;
 }
 attitude(inertial,gyro,accel,dt);
 attitude(q,gyro,accel,dt);
 mag_predict(q,aid,dt);
 if(cal.field)mag_remember(history,q,now);
 result.mag=mag_correct_timed(q,aid,history,cal,mag,mag_stamp,mag_valid,allow_relock);
 result.imu|=ATTITUDE_USABLE;
 return result;
}
float pid(PID*p,float target,float measured,float rate,float dt,bool circular){
 const PidPolicy *policy=p->policy?p->policy:&bench_pid_policy;
 const float e=circular?wrap180(target-measured):target-measured;
 if(isfinite(rate))p->d+=dt/(policy->derivative_tau+dt)*(-rate-p->d);
 else p->d=0;
 const float change=p->reference_initialized?target-p->integral_reference:0;
 const float lag=circular?wrap180(change):change;
 const float reference=target-lag*.7f/(.7f+dt);
 p->integral_reference=circular?wrap180(reference):reference;p->reference_initialized=true;
 // Slow new integral buildup when the command moves away from the measured angle.
 // Opposite-sign error can still unwind existing trim at the full rate.
 const float floor=policy->integral_floor;
 p->integral_weight=lag*e>0&&p->i*e>=0?floor+(1.f-floor)*clampf(1-fabsf(lag)/policy->integral_band,0,1):1;
 p->error=e;p->request=p->kp*e+p->i+p->kd*p->d;
 return clampf(p->request,-.6f,.6f);
}
void pid_feedback(PID*p,float allocated,float dt,bool enabled){
 if(!enabled||p->ki==0){p->i=0;return;}
 const float lost=p->request-allocated;
 if(lost*p->i>0){
  const PidPolicy *policy=p->policy?p->policy:&bench_pid_policy;
  // Unwind in the direction of the lost output without creating an opposite integral.
  p->i-=copysignf(fminf(fabsf(p->i),fabsf(lost)*dt/policy->unwind_tau),p->i);
 }
 if(fabsf(lost)<1e-5f||lost*p->error<=0)p->i=clampf(p->i+p->ki*p->error*dt*p->integral_weight,-.22f,.22f);
}
bool sbus_byte(SBus*s,uint8_t b){
 if(s->n==0 && b!=0x0f)return false;
 s->buf[s->n++]=b;if(s->n<25)return false;s->n=0;
 if(b!=0 && b!=0x04 && b!=0x14 && b!=0x24 && b!=0x34){
  for(unsigned j=1;j<25;j++)if(s->buf[j]==0x0f){
   s->n=(uint8_t)(25-j);memmove(s->buf,s->buf+j,s->n);break;
  }
  return false;
 }
 for(unsigned ch=0;ch<16;ch++){
  const unsigned k=ch*11,i=1+k/8;
  uint32_t packed=(uint32_t)s->buf[i]|((uint32_t)s->buf[i+1]<<8);
  if(i+2<=22)packed|=(uint32_t)s->buf[i+2]<<16;
  s->ch[ch]=(packed>>(k%8))&2047u;
 }
 s->flags=s->buf[23];return true;
}

enum { SBUS_TIMEOUT_MS=85, SBUS_CONFIRM_FRAMES=3, BENCH_SWITCH_LOW=700, BENCH_SWITCH_HIGH=1300, BENCH_THROTTLE_LOW=300 };

static void receiver_disarm(BenchReceiver *r){
 r->armed=false;
 r->low_frames=r->high_frames=0;
}

static void receiver_fault(BenchReceiver *r){
 r->fault=true;
 r->good_frames=0;
 r->decoder.n=0;
 receiver_disarm(r);
}

void bench_receiver_begin(BenchReceiver *r,uint32_t now,bool permit){
 r->now=now;
 r->permit=permit;
 r->fault=false;
 r->confirmed_this_tick=false;
 if(r->good_frames&&now-r->last_good>=SBUS_TIMEOUT_MS)receiver_fault(r);
 if(!permit)receiver_disarm(r);
}

void bench_receiver_byte(BenchReceiver *r,uint8_t byte){
 if(!sbus_byte(&r->decoder,byte))return;
 if(r->decoder.flags&12u){
  receiver_fault(r);
  return;
 }
 r->last_good=r->now;
 if(r->good_frames<SBUS_CONFIRM_FRAMES)r->good_frames++;
 if(!r->permit||r->fault)return;
 const uint16_t *ch=r->decoder.ch;
 const bool high=ch[4]>BENCH_SWITCH_HIGH;
 if(r->armed){
  if(high)return;
  receiver_disarm(r);
 }
 if(ch[2]>=BENCH_THROTTLE_LOW){
  receiver_disarm(r);
  return;
 }
 if(ch[4]<=BENCH_SWITCH_LOW){
  r->high_frames=0;
  if(r->low_frames<SBUS_CONFIRM_FRAMES&&!r->confirmed_this_tick){
   r->low_frames++;
   r->confirmed_this_tick=true;
  }
  return;
 }
 if(r->low_frames<SBUS_CONFIRM_FRAMES){
  receiver_disarm(r);
  return;
 }
 if(!high){
  r->high_frames=0;
  return;
 }
 if(!r->confirmed_this_tick){
  r->confirmed_this_tick=true;
  if(++r->high_frames==SBUS_CONFIRM_FRAMES)r->armed=true;
 }
}

ReceiverCommand bench_receiver_command(const BenchReceiver *r){
 ReceiverCommand command={0};
 if(r->fault)command.status|=BENCH_RX_FAULT;
 if(r->low_frames==SBUS_CONFIRM_FRAMES)command.status|=BENCH_RX_LOW_CONFIRMED;
 if(r->fault||r->good_frames<SBUS_CONFIRM_FRAMES)return command;
 command.status|=BENCH_RX_READY;
 if(r->armed)command.status|=BENCH_RX_ARMED;
 const uint16_t *ch=r->decoder.ch;
 command.goal=(Vec){clampf((ch[0]-992.f)/820.f,-1,1)*25,
                    clampf((ch[1]-992.f)/820.f,-1,1)*25,
                    clampf((ch[3]-992.f)/820.f,-1,1)*35};
 command.collective=clampf((ch[2]-172.f)/1450.f,0,.74f);
 return command;
}

Vec mix(float base,Vec u,float*out){
 const float gain=.23f;
 base=clampf(base,0,1);
 const float a=gain*(u.x+u.y),b=gain*(u.y-u.x),a_abs=fabsf(a),b_abs=fabsf(b);
 const float yaw=gain*u.z,y_lo=fminf(yaw,0),y_hi=fmaxf(yaw,0);
 float scale=1;
 // Opposite motors share centers base-yaw and base+yaw. Bound their half spans first.
 if(a_abs>0)scale=fminf(scale,fminf(.5f,fminf(base-y_lo,1-base+y_hi))/a_abs);
 if(b_abs>0)scale=fminf(scale,fminf(.5f,fminf(base+y_hi,1-base-y_lo))/b_abs);
 if(a_abs+b_abs>0)scale=fminf(scale,2*fminf(base,1-base)/(a_abs+b_abs));
 // For the largest feasible roll/pitch scale, take the closest feasible yaw to the request.
 const float lo=fmaxf(y_lo,fmaxf(base-1+a_abs*scale,-base+b_abs*scale));
 const float hi=fminf(y_hi,fminf(base-a_abs*scale,1-base-b_abs*scale));
 const float z=clampf(clampf(yaw,lo,hi),y_lo,y_hi);
 out[0]=clampf(base-z+a*scale,0,1);out[1]=clampf(base+z+b*scale,0,1);
 out[2]=clampf(base-z-a*scale,0,1);out[3]=clampf(base+z-b*scale,0,1);
 return (Vec){u.x*scale,u.y*scale,z/gain};
}
void pwm_quantize(const float duty[4],unsigned pulses[4]){
 float ticks[4],fraction[4];unsigned floor_ticks[4],same[4],integer_mask=0;
 for(unsigned i=0;i<4;i++){
  if(!isfinite(duty[i])){
   for(unsigned j=0;j<4;j++)pulses[j]=1000;
   return;
  }
  ticks[i]=200.f*clampf(duty[i],0,1);
  floor_ticks[i]=(unsigned)ticks[i];
  fraction[i]=ticks[i]-floor_ticks[i];
  if(fraction[i]==0)integer_mask|=1u<<i;
  same[i]=i;
  for(unsigned j=0;j<i;j++)if(ticks[j]==ticks[i]){same[i]=j;break;}
 }
 // Compare the nearest legal integer combinations. Equal inputs round together.
 const float budget=.75f,eps=.0001f;
 unsigned best=0;
 float excess_best=INFINITY,total_best=INFINITY,attitude_best=INFINITY,yaw_best=INFINITY;
 for(unsigned mask=0;mask<16;mask++){
  if(mask&integer_mask)continue;
  float error[4];
  bool valid=true;
  for(unsigned i=0;i<4;i++){
   const unsigned up=(mask>>i)&1u;
   if(up!=((mask>>same[i])&1u)){valid=false;break;}
   error[i]=up-fraction[i];
  }
  if(!valid)continue;
  const float first=error[0]+error[2],second=error[1]+error[3];
  const float total=fabsf(first+second),yaw=fabsf(second-first);
  const float a=error[0]-error[2],b=error[1]-error[3];
  // Roll and pitch squared together equal twice the two opposite-pair differences squared.
  const float attitude=2*(a*a+b*b)+.2f*yaw*yaw;
  const float excess=fmaxf(0,total-budget);
  if(excess>excess_best+eps)continue;
  if(excess>=excess_best-eps){
   if(attitude>attitude_best+eps)continue;
   if(attitude>=attitude_best-eps){
    if(total>total_best+eps)continue;
    if(total>=total_best-eps&&yaw>=yaw_best-eps)continue;
   }
  }
  best=mask;excess_best=excess;total_best=total;attitude_best=attitude;yaw_best=yaw;
 }
 for(unsigned i=0;i<4;i++)pulses[i]=1000u+floor_ticks[i]+((best>>i)&1u);
}
void flight_control_update(PID axis[3],Vec goal,Vec pose,Vec rates,float dt,float base,
                           bool enabled,bool shape_integral,ControlOutput *out){
 const Vec requested={pid(axis,goal.x,pose.x,rates.x,dt,false),
  pid(axis+1,goal.y,pose.y,rates.y,dt,false),pid(axis+2,goal.z,pose.z,rates.z,dt,true)};
 out->derivative=(Vec){axis[0].kd*axis[0].d,axis[1].kd*axis[1].d,axis[2].kd*axis[2].d};
 out->integral=(Vec){axis[0].i,axis[1].i,axis[2].i};
 out->requested=enabled?requested:(Vec){0};
 out->allocated=mix(base,out->requested,out->duty);
 if(!shape_integral)for(unsigned i=0;i<3;i++)axis[i].integral_weight=1;
 pid_feedback(axis,out->allocated.x,dt,enabled);
 pid_feedback(axis+1,out->allocated.y,dt,enabled);
 pid_feedback(axis+2,out->allocated.z,dt,enabled);
 pwm_quantize(out->duty,out->pulses);
}
bool bench_transport_allowed(const char *line,bool ble,bool write_jumper){
 if(!ble)return true;
 if(!strcmp(line,"Q"))return true;
 return write_jumper&&(!strcmp(line,"B,0")||!strncmp(line,"P,",2)||!strncmp(line,"C,",2)||!strncmp(line,"M,",2));
}
