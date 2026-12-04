#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "core.h"

static float timed_yaw(float t){return 58.f*sinf(2.1f*fmaxf(t-1.f,0.f));}

static void feed_receiver(BenchReceiver *receiver,unsigned throttle,unsigned sw,uint8_t flags){
 const unsigned channels[]={992,992,throttle,992,sw};
 uint8_t frame[25]={0x0f};
 frame[23]=flags;
 for(unsigned i=0;i<sizeof channels/sizeof channels[0];i++)
  for(unsigned bit=0;bit<11;bit++){
   const unsigned index=i*11+bit;
   frame[1+index/8]|=((channels[i]>>bit)&1u)<<(index%8);
  }
 for(unsigned i=0;i<sizeof frame;i++)bench_receiver_byte(receiver,frame[i]);
}

static unsigned receiver_tick(BenchReceiver *r,uint32_t now,bool permit,unsigned throttle,unsigned sw){
 bench_receiver_begin(r,now,permit);
 feed_receiver(r,throttle,sw,0);
 return bench_receiver_command(r).status;
}

static void check_receiver(void){
 BenchReceiver r={0};
 const uint32_t epoch=UINT32_MAX-145u;
 for(unsigned i=0;i<10;i++){
  const unsigned status=receiver_tick(&r,epoch+10*i,true,172,i%2?1310:1290);
  assert(status==(i>=2?BENCH_RX_READY:0));
 }
 bench_receiver_begin(&r,epoch+100u,true);
 for(unsigned i=0;i<3;i++)feed_receiver(&r,172,172,0);
 assert(r.low_frames==1);
 assert(receiver_tick(&r,epoch+110u,true,172,700)==BENCH_RX_READY);
 assert(receiver_tick(&r,epoch+120u,true,172,172)==(BENCH_RX_READY|BENCH_RX_LOW_CONFIRMED));
 receiver_tick(&r,epoch+130u,true,172,992);
 bench_receiver_begin(&r,epoch+140u,true);
 for(unsigned i=0;i<3;i++)feed_receiver(&r,172,1800,0);
 assert(!r.armed&&r.high_frames==1);
 assert(!(receiver_tick(&r,epoch+150u,true,172,1800)&BENCH_RX_ARMED));
 assert(receiver_tick(&r,epoch+160u,true,172,1800)&BENCH_RX_ARMED);
 bench_receiver_begin(&r,epoch+170u,true);
 feed_receiver(&r,1900,1800,8);
 for(unsigned i=0;i<3;i++)feed_receiver(&r,172,1800,0);
 const ReceiverCommand fault=bench_receiver_command(&r);
 assert(fault.status==BENCH_RX_FAULT&&fault.collective==0&&fault.goal.x==0);
 assert(receiver_tick(&r,epoch+180u,true,172,1800)==BENCH_RX_READY);
 for(unsigned i=0;i<3;i++)receiver_tick(&r,epoch+190u+10u*i,true,172,172);
 // High throttle while awaiting confirmation requires a fresh low sequence.
 assert(receiver_tick(&r,epoch+220u,true,300,1800)==BENCH_RX_READY);
 for(unsigned i=0;i<4;i++)
  assert(receiver_tick(&r,epoch+230u+10u*i,true,172,1800)==BENCH_RX_READY);
 bench_receiver_begin(&r,epoch+344u,true);
 assert(bench_receiver_command(&r).status==BENCH_RX_READY);
 bench_receiver_begin(&r,epoch+345u,true);
 assert(bench_receiver_command(&r).status==BENCH_RX_FAULT);
 assert(receiver_tick(&r,epoch+350u,true,172,172)==0);
 assert(receiver_tick(&r,epoch+360u,true,172,172)==0);
 assert(receiver_tick(&r,epoch+370u,true,172,172)==(BENCH_RX_READY|BENCH_RX_LOW_CONFIRMED));
 for(unsigned i=0;i<3;i++)receiver_tick(&r,epoch+380u+10u*i,true,172,1800);
 assert(r.armed);
 bench_receiver_begin(&r,epoch+405u,false);
 assert(bench_receiver_command(&r).status==BENCH_RX_READY);
 assert(receiver_tick(&r,epoch+410u,true,172,1800)==BENCH_RX_READY);
}

static void check_magnetic_timing(MagCal cal){
 MagHistory history={0};MagAid aligned={0},arrival={0};
 Att corrected={.w=1},uncorrected=corrected;
 const uint32_t epoch=UINT32_MAX-820u;
 unsigned capture=73,count=0;
 float good_sq=0,late_sq=0;
 for(unsigned t=5;t<=15000;t+=5){
  const float yaw=timed_yaw(t*.001f);
  const Vec gyro={0,0,(yaw-timed_yaw((t-5)*.001f))/.005f+.12f},up={0,0,1};
  attitude(&corrected,gyro,up,.005f);mag_predict(&corrected,&aligned,.005f);
  attitude(&uncorrected,gyro,up,.005f);mag_predict(&uncorrected,&arrival,.005f);
  mag_remember(&history,&corrected,epoch+t);
  if(t>=capture+52u){
   const float angle=timed_yaw(capture*.001f)*DEG;
   const Vec raw={27*cosf(angle)/cal.scale.x+cal.offset.x,-27*sinf(angle)/cal.scale.y+cal.offset.y,34/cal.scale.z+cal.offset.z};
   assert(mag_correct_timed(&corrected,&aligned,&history,cal,raw,epoch+capture,true,false)==7);
   if(t>200){
    const float yaw=angles(&corrected).z,trim=aligned.rate_trim;
    assert(mag_correct_timed(&corrected,&aligned,&history,cal,(Vec){0},epoch+capture-5,true,false)==7);
    assert(aligned.stamp==epoch+capture&&aligned.rate_trim==trim&&angles(&corrected).z==yaw);
   }
   mag_correct(&uncorrected,&arrival,cal,raw,epoch+capture,true,false);
   if(t>2000){good_sq+=aligned.innovation*aligned.innovation;late_sq+=arrival.innovation*arrival.innovation;count++;}
   capture+=70;
  }
 }
 assert(count>180&&good_sq<.005f*late_sq);
 printf("52 ms compass delay, innovation RMS %.3f to %.3f degrees\n",sqrtf(late_sq/count),sqrtf(good_sq/count));
 const uint32_t saved=aligned.stamp;
 const Vec raw={27/cal.scale.x+cal.offset.x,cal.offset.y,34/cal.scale.z+cal.offset.z};
 const float yaw=angles(&corrected).z,trim=aligned.rate_trim;
 assert(mag_correct_timed(&corrected,&aligned,&history,cal,raw,epoch+14800,true,false)==7);
 assert(aligned.stamp==saved&&aligned.rate_trim==trim&&angles(&corrected).z==yaw);
 assert(mag_correct_timed(&corrected,&aligned,&history,cal,raw,epoch+15005,true,false)==3&&aligned.stamp==saved);
}
static void check_imu_boot(void){
 const uint32_t epoch=UINT32_MAX-70u;
 const Vec level={0,0,1},gyro={.35f,-.22f,.40f};
 ImuBoot boot={0};
 for(unsigned ms=0;ms<995;ms+=3){
  assert(!imu_boot_update(&boot,level,gyro,epoch+ms,true));
  assert(!imu_boot_update(&boot,level,gyro,epoch+ms,true));
 }
 assert(boot.samples==332&&!boot.ready);
 assert(imu_boot_update(&boot,level,gyro,epoch+996,true)&&boot.ready&&boot.samples==333);
 const Vec corrected=imu_boot_rate(&boot,gyro);
 assert(corrected.x==0&&corrected.y==0&&corrected.z==0);
 assert(!imu_boot_update(&boot,level,gyro,epoch+1001,false)&&boot.ready);

 boot=(ImuBoot){0};
 for(unsigned ms=0;ms<1500;ms+=5){
  const Vec oscillating=(Vec){(ms/5u)%2u?3.f:-3.f,0,0};
  assert(!imu_boot_update(&boot,level,oscillating,epoch+ms,true));
 }
 assert(boot.samples<=1);
 boot=(ImuBoot){0};
 for(unsigned ms=0;ms<=995;ms+=5){
  const float tilt=.070f*ms/995.f;
  assert(!imu_boot_update(&boot,(Vec){sinf(tilt),0,cosf(tilt)},gyro,epoch+ms,true));
 }
 assert(boot.samples<50);
 assert(!imu_boot_update(&boot,level,gyro,epoch+1020,true)&&boot.samples==1);
 assert(!imu_boot_update(&boot,level,gyro,epoch+1025,false)&&boot.samples==0);
}
static void check_attitude_recovery(void){
 const uint32_t epoch=UINT32_MAX-80u;
 const float yaw=29.f,roll=37.f*DEG;
 const Vec up={0,0,1},tilted={0,sinf(roll),cosf(roll)},still={0};
 const MagCal cal={.scale={1,1,1},.field=43.f};
 const Vec field={27,0,34};
 Att q={.w=cosf(yaw*DEG/2),.z=sinf(yaw*DEG/2)},inertial=q;
 MagAid mag={0};MagHistory history={0};AttitudeContinuity imu={0};
 AttitudeResult s=flight_attitude_update(&q,&inertial,&mag,&history,&imu,still,up,.005f,epoch,true,cal,field,epoch,true,false);
 assert(s.imu==ATTITUDE_USABLE&&s.mag==7);
 s=flight_attitude_update(&q,&inertial,&mag,&history,&imu,(Vec){0,0,120},up,.020f,epoch+20,true,cal,field,epoch+10,true,false);
 assert(s.imu==ATTITUDE_USABLE&&s.mag==3);
 assert(fabsf(angles(&q).z-yaw-.6f)<.002f);
 const float held_yaw=angles(&q).z;
 for(unsigned ms=25;ms<=370;ms+=5){
  s=flight_attitude_update(&q,&inertial,&mag,&history,&imu,still,up,.005f,epoch+ms,false,cal,field,epoch+ms,true,false);
  assert(s.imu==(ms>70?ATTITUDE_WAITING:0u)&&!history.count);
  assert(angles(&q).z==held_yaw);
 }
 for(unsigned ms=375;ms<430;ms+=5){
  s=flight_attitude_update(&q,&inertial,&mag,&history,&imu,(Vec){0,10,0},tilted,.005f,epoch+ms,true,cal,field,epoch+ms,true,false);
  assert(s.imu==ATTITUDE_WAITING&&!history.count);
 }
 for(unsigned ms=430;ms<=530;ms+=5){
  s=flight_attitude_update(&q,&inertial,&mag,&history,&imu,still,tilted,.005f,epoch+ms,true,cal,field,epoch+ms-5,true,false);
  assert(s.imu==(ms<530?ATTITUDE_WAITING:(ATTITUDE_USABLE|ATTITUDE_RELEVELED)));
 }
 const Vec pose=angles(&q);
 assert(fabsf(pose.x-37.f)<.001f&&fabsf(pose.z-held_yaw)<.001f&&s.mag==3);
 assert(mag.initialized&&mag.stamp==epoch); // Compass reference survived; samples from the gap did not.
}
int main(void){
 check_imu_boot();
 check_attitude_recovery();
 Att q={.w=1};
 attitude_level(&q,(Vec){0,sinf(24*DEG),cosf(24*DEG)});
 for(unsigned i=0;i<800;i++)attitude(&q,(Vec){0},(Vec){0,sinf(24*DEG),cosf(24*DEG)},.005f);
 Vec a=angles(&q);assert(fabsf(a.x-24)<.4f&&fabsf(a.y)<.01f);
 Att prior={.w=cosf(47*DEG/2),.z=sinf(47*DEG/2)};
 attitude_level(&prior,(Vec){sinf(31*DEG),sinf(36*DEG)*cosf(31*DEG),cosf(36*DEG)*cosf(31*DEG)});
 const Vec start=angles(&prior);
 assert(fabsf(start.x-36)<.001f&&fabsf(start.y+31)<.001f&&fabsf(start.z-47)<.001f);
 Att disturbed={.w=1};attitude_level(&disturbed,(Vec){0,0,1});
 for(unsigned i=0;i<400;i++)attitude(&disturbed,(Vec){0,.25f,0},(Vec){0,0,1},.005f);
 const float bias_before=disturbed.bias.y;
 for(unsigned i=0;i<600;i++){
  attitude(&disturbed,(Vec){0,.25f,0},(Vec){sinf(20*DEG),0,cosf(20*DEG)},.005f);
  assert(disturbed.gravity_weight==0&&fabsf(disturbed.gravity_norm-1)<1e-5f);
 }
 assert(fabsf(angles(&disturbed).y)<.9f&&disturbed.bias.y==bias_before);
 for(unsigned i=0;i<140;i++)attitude(&disturbed,(Vec){0,.25f,0},(Vec){0,0,1},.005f);
 assert(disturbed.gravity_weight>.94f&&fabsf(angles(&disturbed).y)<.55f);
 const MagCal cal={.offset={9,-6,4},.scale={1.12f,.88f,1.04f},.field=43.42f};
 assert(mag_cal_valid(cal)&&!mag_cal_valid((MagCal){.field=NAN}));
 MagCal full;
 assert(mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42,0.13,-0.09,0.1",&full));
 const Vec corrected=mag_calibrate(full,(Vec){11,-3,8});
 assert(fabsf(corrected.x-2.27f)<.001f&&fabsf(corrected.y-3.30f)<.001f&&fabsf(corrected.z-4.28f)<.001f);
 assert(!mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42,1.3,0,0",&full));
 assert(!mag_parse_cal("M,9,-6,4,2.9,2.9,2.9,43.42,0.5,0,0",&full));
 assert(!mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42,0.13,-0.09",&full));
 assert(!mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42,0.13,-0.09,0.1,0",&full));
 assert(!mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42,nan,0,0",&full));
 assert(mag_parse_cal("M,9,-6,4,1.12,0.88,1.04,43.42",&full)&&full.coupling.x==0);
 assert(mag_parse_cal("M,0",&full)&&full.field==0);
 const Vec mag={27/cal.scale.x+9,-6,34/cal.scale.z+4};
 check_magnetic_timing(cal);
 MagAid aid={0};Att inertial={.w=1},fused=inertial;
 for(uint32_t ms=5;ms<=20000;ms+=5){
  attitude(&inertial,(Vec){0,0,1.05f},(Vec){0,0,1},.005f);
  attitude(&fused,(Vec){0,0,1.05f},(Vec){0,0,1},.005f);
  mag_predict(&fused,&aid,.005f);
  assert(mag_correct(&fused,&aid,cal,mag,(ms/70)*70,true,false)==7);
 }
 assert(angles(&inertial).z>20.f&&fabsf(angles(&fused).z)<.08f);
 assert(fabsf(aid.rate_trim+1.05f)<.02f);
 const float yaw_before=angles(&fused).z;
 const float trim_before=aid.rate_trim;
 for(uint32_t ms=20005;ms<=26000;ms+=5){
  attitude(&fused,(Vec){0,0,1.05f},(Vec){0,0,1},.005f);
  mag_predict(&fused,&aid,.005f);
  assert(mag_correct(&fused,&aid,cal,mag,19950,false,false)==3);
 }
 assert(fabsf(angles(&fused).z-yaw_before)<.05f&&aid.rate_trim==trim_before);
 const Vec rotated={27*cosf(28*DEG)/cal.scale.x+9,27*sinf(28*DEG)/cal.scale.y-6,mag.z};
 const Vec tipped={40/cal.scale.x+9,-6,sqrtf(27*27+34*34-40*40)/cal.scale.z+4};
 assert(mag_correct(&fused,&aid,cal,rotated,26070,true,false)==11);
 assert(mag_correct(&fused,&aid,cal,tipped,26140,true,false)==11);
 assert(mag_correct(&fused,&aid,cal,(Vec){100,100,100},26210,true,false)==11);
 assert(aid.rate_trim==trim_before);
 assert(mag_correct(&fused,&aid,cal,mag,26280,true,false)==3);
 assert(mag_correct(&fused,&aid,cal,mag,26280,true,false)==3);
 assert(mag_correct(&fused,&aid,cal,mag,26350,true,false)==3);
 assert(mag_correct(&fused,&aid,cal,mag,26420,true,false)==7);
 const float fixed=angles(&fused).z;
 assert(mag_correct(&fused,&aid,cal,mag,26420,true,false)==7&&fabsf(angles(&fused).z-fixed)<.001f);
 Att relock={.w=1};attitude_level(&relock,(Vec){0,0,1});
 MagAid gap={0};
 assert(mag_correct(&relock,&gap,cal,mag,100,true,true)==7);
 for(unsigned i=0;i<1600;i++)attitude(&relock,(Vec){0,0,2.5f},(Vec){0,0,1},.005f);
 assert(mag_correct(&relock,&gap,cal,mag,100,false,true)==3);
 assert(fabsf(angles(&relock).z-20)<.01f);
 Att protected=relock;MagAid gated=gap;
 assert(mag_correct(&protected,&gated,cal,mag,8170,true,false)==11);
 assert(mag_correct(&protected,&gated,cal,mag,8240,true,true)==11);
 protected=relock;gated=gap;
 assert(mag_correct(&protected,&gated,cal,tipped,8170,true,true)==11);
 protected=relock;gated=gap;
 assert(mag_correct(&protected,&gated,cal,mag,8170,true,true)==19);
 assert(mag_correct(&protected,&gated,cal,mag,8170,true,false)==11);
 assert(mag_correct(&protected,&gated,cal,mag,8240,true,true)==11);
 for(unsigned i=0;i<7;i++){
  const float start=angles(&relock).z;
  assert(mag_correct(&relock,&gap,cal,mag,8170+70*i,true,true)==19);
  assert(fabsf(angles(&relock).z-start)<1e-5f);
 }
 assert(mag_correct(&relock,&gap,cal,mag,8660,true,true)==23);
 for(uint32_t ms=8730;ms<=15000;ms+=70){
  const float start=angles(&relock).z;
  const unsigned flags=mag_correct(&relock,&gap,cal,mag,ms,true,true);
  if(flags==23)assert(fabsf(angles(&relock).z-start)<=.281f&&gap.rate_trim==0);
  else if(flags==39)assert(gap.rate_trim==0);
  else assert(flags==7);
 }
 assert(fabsf(angles(&relock).z)<.3f);
 // Keep the learned trim while clearing the accumulated angle. A persistent change
 // must still reach the bias estimator after the alignment timeout.
 for(unsigned persistent=0;persistent<=1;persistent++){
  Att body={.w=1};MagAid compass={0};
  float initial_yaw=0,initial_trim=0,undershoot=0;
  bool alignment_seen=false;
  uint32_t alignment_start=0,learning_resumed=0;
  for(uint32_t ms=0;ms<=52000;ms+=5){
   const bool outage=ms>=20000&&ms<24000;
   const float rate=(outage||(persistent&&ms>=24000))?3.55f:1.05f;
   attitude(&body,(Vec){0,0,rate},(Vec){0,0,1},.005f);
   mag_predict(&body,&compass,.005f);
   const unsigned flags=mag_correct(&body,&compass,cal,mag,(ms/70)*70,!outage,true);
   const float yaw=angles(&body).z;
   if(ms<20000){initial_yaw=yaw;initial_trim=compass.rate_trim;}
   if(ms<24000)continue;
   if(flags&32){
    assert(compass.rate_trim==initial_trim);
    if(!alignment_seen)alignment_start=compass.stamp;
    alignment_seen=true;
   }else if(alignment_seen&&!learning_resumed)learning_resumed=compass.stamp;
   undershoot=fmaxf(undershoot,initial_yaw-yaw);
  }
  assert(alignment_seen&&learning_resumed);
  if(persistent)assert(learning_resumed-alignment_start==3500u&&fabsf(compass.rate_trim+3.55f)<.02f);
  else assert(learning_resumed-alignment_start<2500u&&undershoot<.15f);
 }
 const Vec tilt_before=angles(&q);
 mag_predict(&q,&aid,.5f);
 const Vec tilt_after=angles(&q);
 assert(fabsf(tilt_after.x-tilt_before.x)<.001f&&fabsf(tilt_after.y-tilt_before.y)<.001f);
 PID p={.kp=.022f,.ki=.009f,.kd=.004f};
 for(unsigned i=0;i<1000;i++){
  assert(pid(&p,200,0,0,.005f,false)<=.6f);pid_feedback(&p,.6f,.005f,true);
 }
 assert(fabsf(p.i)<.01f);
 p=(PID){.kp=.02f,.kd=.002f};
 assert(fabsf(pid(&p,-179,179,0,.005f,true)-.04f)<.001f);
 assert(fabsf(pid(&p,-179,-179,0,.005f,true))<1e-6f&&p.d==0);
 assert(fabsf(pid(&p,-179,-179,20,.005f,true)+.005f)<1e-6f);
 assert(pid(&p,-179,-179,NAN,.005f,true)==0&&p.d==0);
 const float roll=25*DEG,pitch=38*DEG;
 const float sr=sinf(roll),cr=cosf(roll),sp=sinf(pitch),cp=cosf(pitch);
 Att tilted={.w=1};
 attitude_level(&tilted,(Vec){-sp,sr*cp,cr*cp});
 const Vec projected=attitude_rates(&tilted,(Vec){12-sp*45,17*cr+45*sr*cp,-17*sr+45*cr*cp});
 assert(fabsf(projected.x-12)<1e-4f&&fabsf(projected.y-17)<1e-4f&&fabsf(projected.z-45)<1e-4f);
 attitude_level(&tilted,(Vec){-1,0,0});
 const Vec singular=attitude_rates(&tilted,(Vec){12,17,45});
 assert(singular.x==12&&singular.y==0&&singular.z==0);
 unsigned channels[16];uint8_t b[25]={0x0f};b[23]=8;
 for(unsigned i=0;i<16;i++){
  channels[i]=(172+i*113)&2047u;
  for(unsigned bit=0;bit<11;bit++){unsigned k=i*11+bit;b[1+k/8]|=((channels[i]>>bit)&1u)<<(k%8);}
 }
 SBus s={0};assert(!sbus_byte(&s,0xfc));
 for(unsigned i=0;i<24;i++)assert(!sbus_byte(&s,b[i]));
 assert(sbus_byte(&s,b[24])&&s.flags==8);
 for(unsigned i=0;i<16;i++)assert(s.ch[i]==channels[i]);
 check_receiver();
 float m[4];mix(.4f,(Vec){.1f,0,0},m);assert(m[0]>m[1]&&m[3]>m[2]);
 const Vec constrained=mix(.08f,(Vec){.5f,0,.5f},m);
 assert(fabsf(constrained.x-.08f/.23f)<1e-6f&&constrained.y==0&&fabsf(constrained.z)<1e-6f);
 assert(fabsf((m[0]+m[1]+m[2]+m[3])*.25f-.08f)<1e-6f);
 assert(fabsf(m[0]+m[1]-m[2]-m[3])<1e-6f);
 const Vec assist=mix(.1f,(Vec){.6f,-.6f,.6f},m);
 assert(fabsf(assist.x-.1f/.23f)<1e-6f&&fabsf(assist.z-assist.x)<1e-6f);
 const Vec nominal=mix(.45f,(Vec){.6f,.6f,.6f},m);
 assert(fabsf(nominal.x-.6f)<1e-6f&&fabsf(nominal.z-.6f)<1e-6f);
 unsigned pulse[4];
 pwm_quantize((float[]){.041f,.041f,.041f,.041f},pulse);
 for(unsigned i=0;i<4;i++)assert(pulse[i]==1008);
 pwm_quantize((float[]){0,.25f,1,.5f},pulse);
 assert(pulse[0]==1000&&pulse[1]==1050&&pulse[2]==1200&&pulse[3]==1100);
 pwm_quantize((float[]){0,NAN,.3f,1},pulse);
 for(unsigned i=0;i<4;i++)assert(pulse[i]==1000);
 mix(.079f,(Vec){0,0,.2f},m);pwm_quantize(m,pulse);
 assert(pulse[0]==pulse[2]&&pulse[1]==pulse[3]);
 for(unsigned n=0;n<1000;n++){
  const float t=n*.11f,base=.03f+.17f*(n%83)/82.f;
  mix(base,(Vec){.6f*sinf(t),.6f*cosf(1.3f*t),.6f*sinf(1.9f*t)},m);
  pwm_quantize(m,pulse);
  float total_error=0;
  for(unsigned i=0;i<4;i++){
   assert(pulse[i]>=1000&&pulse[i]<=1200&&fabsf((pulse[i]-1000u)-200*m[i])<1.001f);
   total_error+=(pulse[i]-1000u)-200*m[i];
   for(unsigned j=0;j<i;j++)if(m[i]==m[j])assert(pulse[i]==pulse[j]);
  }
  assert(fabsf(total_error)<=.751f);
 }
 p=(PID){.kp=.05f,.ki=.09f};
 for(unsigned i=0;i<400;i++){
  const float y=pid(&p,5,0,0,.005f,true);
  const Vec got=mix(.04f,(Vec){.4f,.4f,y},m);pid_feedback(&p,got.z,.005f,true);
 }
 assert(fabsf(p.i)<1e-6f&&fabsf(pid(&p,5,0,0,.005f,true)-.25f)<1e-6f);
 p.i=.16f;
 for(unsigned i=0;i<60;i++){pid(&p,5,0,0,.005f,true);pid_feedback(&p,0,.005f,true);}
 assert(fabsf(p.i)<1e-6f);
 assert(bench_transport_allowed("Q",true,false));
 assert(!bench_transport_allowed("P,0,1,0,0",true,false));
 assert(!bench_transport_allowed("B,0",true,false));
 assert(bench_transport_allowed("B,0",true,true));
 assert(bench_transport_allowed("C,0,0,0,1,1,1",true,true));
 assert(bench_transport_allowed("M,0",true,true)&&!bench_transport_allowed("M,0",true,false));
 assert(!bench_transport_allowed("B,1",true,true));
 assert(!bench_transport_allowed("H",true,true));
 assert(bench_transport_allowed("B,1",false,false));
 puts("Firmware core: attitude, magnetic yaw drift and fallback, anti-windup, SBUS and mixer passed.");
}
