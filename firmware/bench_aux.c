#include "bench_aux.h"
#include "board.h"
#include <math.h>
#include <string.h>

static int16_t be(const uint8_t *b){return (int16_t)((uint16_t)b[0]<<8|b[1]);}
static uint16_t le(const uint8_t *b){return (uint16_t)((uint16_t)b[1]<<8|b[0]);}
static bool valid(float pa,float temp){return pa>=28000&&pa<=115000&&temp>=-45&&temp<=90;}
bool decode_hmc(const uint8_t b[6],Vec *value){
 const int16_t x=be(b),z=be(b+2),y=be(b+4);
 if(x< -2048||y< -2048||z< -2048||x>2047||y>2047||z>2047)return false;
 *value=(Vec){x*(100.f/1090.f),y*(100.f/1090.f),z*(100.f/1090.f)};return true;
}
bool bmp180_convert(Bmp180 c,uint32_t ut,uint32_t up,unsigned oss,float *pa,float *temp){
 if(!c.ac4||!c.ac5||!c.ac6||oss>3||ut>65535u||!ut||up>=(1u<<(16+oss))||!up)return false;
 int64_t x1=((int64_t)ut-c.ac6)*c.ac5>>15,denom=x1+c.md;
 if(!denom)return false;
 int64_t b5=x1+(int64_t)c.mc*2048/denom,b6=b5-4000;
 if(b5< -8000||b5>15000)return false;
 x1=(c.b2*(b6*b6>>12))>>11;
 int64_t x2=(c.ac2*b6)>>11,x3=x1+x2;
 int64_t b3=((c.ac1*4+x3)*(1u<<oss)+2)>>2;
 x1=(c.ac3*b6)>>13;x2=(c.b1*(b6*b6>>12))>>16;x3=(x1+x2+2)>>2;
 int64_t b4=(c.ac4*(x3+32768))>>15;
 if(b4<=0||(int64_t)up<b3)return false;
 int64_t p=((int64_t)up-b3)*(100000u>>oss)/b4;
 if(p<20000||p>130000)return false;
 x1=(p>>8)*(p>>8);x1=(x1*3038)>>16;x2=(-7357*p)>>16;
 const float pressure=(float)(p+((x1+x2+3791)>>4)),t=(float)((b5+8)>>4)*.1f;
 if(!valid(pressure,t))return false;
 *pa=pressure;*temp=t;return true;
}
bool bmp280_convert(Bmp280 c,uint32_t ut,uint32_t up,float *pa,float *temp){
 if(!c.t1||!c.p1||ut>=1048576u||up>=1048576u||ut==0x80000||up==0x80000)return false;
 int64_t a=(int64_t)(ut>>3)-(int64_t)c.t1*2,b=(int64_t)(ut>>4)-c.t1;
 const int64_t fine=(a*c.t2>>11)+(((b*b>>12)*c.t3)>>14);
 const float t=(float)((fine*5+128)>>8)*.01f;
 if(t< -45||t>90)return false;
 int64_t v1=fine-128000, v2=v1*v1*c.p6+((v1*c.p5)*131072)+(int64_t)c.p4*34359738368LL;
 v1=(v1*v1*c.p3>>8)+v1*c.p2*4096;
 const int64_t factor=(1LL<<47)+v1;
 if(factor<=0)return false;
 v1=(int64_t)(((uint64_t)factor*c.p1)>>33);
 if(v1<=0)return false;
 const int64_t numerator=((1048576LL-up)*2147483648LL)-v2;
 // Split the quotient before multiplication to guard malformed trim words.
 int64_t p=(numerator/v1)*3125+(numerator%v1)*3125/v1;
 if(p<0||p>9000000000LL)return false; // intermediate is Q16, final result is Q8
 v1=(c.p9*(p>>13)*(p>>13))>>25;v2=(c.p8*p)>>19;
 const float pressure=(float)(((p+v1+v2)>>8)+(int64_t)c.p7*16)/256.f;
 if(!valid(pressure,t))return false;
 *pa=pressure;*temp=t;return true;
}

bool ms5611_prom_valid(const uint16_t prom[8]){
 for(unsigned i=1;i<=6;i++)if(!prom[i]||prom[i]==0xffffu)return false;
 uint16_t crc=0;
 for(unsigned i=0;i<16;i++){
  const uint16_t word=i==15?0:prom[i/2];
  crc^=(uint8_t)(word>>((i&1u)?0:8));
  for(unsigned bit=0;bit<8;bit++)crc=(uint16_t)((crc<<1)^((crc&0x8000u)?0x3000u:0u));
 }
 return (crc>>12)==(prom[7]&15u);
}
bool ms5611_convert(const uint16_t c[8],uint32_t d1,uint32_t d2,float *pa,float *temp){
 if(!d1||!d2||d1>=0xffffffu||d2>=0xffffffu)return false;
 const int64_t delta=(int64_t)d2-(int64_t)c[5]*256;
 int64_t t=2000+delta*c[6]/8388608;
 int64_t offset=(int64_t)c[2]*65536+delta*c[4]/128;
 int64_t sensitivity=(int64_t)c[1]*32768+delta*c[3]/256;
 if(t<2000){
  const int64_t low=t-2000,squared=low*low;
  offset-=5*squared/2;
  sensitivity-=5*squared/4;
  if(t<-1500){
   const int64_t cold=t+1500;
   offset-=7*cold*cold;
   sensitivity-=11*cold*cold/2;
  }
  t-=delta*delta/2147483648LL;
 }
 const float p=(float)(((int64_t)d1*sensitivity/2097152-offset)/32768);
 const float celsius=(float)t*.01f;
 if(!valid(p,celsius))return false;
 *pa=p;*temp=celsius;
 return true;
}

static const uint8_t hmc=0x1e;
enum { MS5611_RESET=6, MS5611_PROM, MS5611_START_TEMP, MS5611_READ_TEMP, MS5611_START_PRESSURE, MS5611_READ_PRESSURE };
static unsigned mag_phase,bar_phase,mode,cal_off;
static uint32_t mag_due,bar_due,mag_start,mag_stamp,mag_observed,bar_stamp,bar_observed,bar_start,ut;
static bool mag_new,bar_new,turn;
static uint8_t bar_addr=0x76,cal[24];
static uint16_t ms5611_prom[8];
static Bmp180 b180;static Bmp280 b280;static AuxSample s;
static bool due(uint32_t now,uint32_t deadline){return (int32_t)(now-deadline)>=0;}
static void mag_step(uint32_t ms){
 if(!due(ms,mag_due))return;
 uint8_t b[6];bool ok=false;
 switch(mag_phase){
  case 0:ok=i2c_read(hmc,0x0a,b,3)&&memcmp(b,"H43",3)==0;break;
  case 1:ok=i2c_write(hmc,0x00,0x70);break; // Eight averages per result.
  case 2:ok=i2c_write(hmc,0x01,0x20);break; // nominal 1090 counts / G
  case 3:
   if(i2c_write(hmc,0x02,0x01)){mag_start=ms;mag_due=ms+10;mag_phase=4;return;}
   break;
  case 4:
   if(i2c_read(hmc,0x09,b,1)){
    if((b[0]&3u)==1u){mag_phase=5;return;}
    if(ms-mag_start<50u)return;
   }
   break;
  case 5:
   if(i2c_read(hmc,0x03,b,6)){
    mag_new=decode_hmc(b,&s.mag);
    // Approximate center of the nominal six-millisecond single conversion.
    if(mag_new){mag_stamp=ms;mag_observed=mag_start+3u;}
    mag_phase=3;mag_due=mag_start+70u;return;
   }
   break;
 }
 if(ok){mag_phase++;mag_due=ms;}
 else {mag_phase=0;mag_new=false;mag_due=ms+1400;}
}
static bool parse_cal(void){
 if(mode==180){
  b180=(Bmp180){.ac1=be(cal),.ac2=be(cal+2),.ac3=be(cal+4),.ac4=(uint16_t)be(cal+6),
   .ac5=(uint16_t)be(cal+8),.ac6=(uint16_t)be(cal+10),.b1=be(cal+12),.b2=be(cal+14),
   .mb=be(cal+16),.mc=be(cal+18),.md=be(cal+20)};
  return b180.ac4&&b180.ac5&&b180.ac6&&b180.ac4!=65535&&b180.ac5!=65535&&b180.ac6!=65535;
 }
 b280=(Bmp280){.t1=le(cal),.t2=(int16_t)le(cal+2),.t3=(int16_t)le(cal+4),
  .p1=le(cal+6),.p2=(int16_t)le(cal+8),.p3=(int16_t)le(cal+10),.p4=(int16_t)le(cal+12),
  .p5=(int16_t)le(cal+14),.p6=(int16_t)le(cal+16),.p7=(int16_t)le(cal+18),.p8=(int16_t)le(cal+20),.p9=(int16_t)le(cal+22)};
 return b280.t1&&b280.p1&&b280.t1!=65535&&b280.p1!=65535;
}
static uint32_t raw20(const uint8_t *b){return (uint32_t)b[0]<<12|(uint32_t)b[1]<<4|b[2]>>4;}
static uint32_t raw24(const uint8_t *b){return (uint32_t)b[0]<<16|(uint32_t)b[1]<<8|b[2];}
static void baro_step(uint32_t ms){
 if(!due(ms,bar_due))return;
 bool ok=false;uint8_t b[6];
 switch(bar_phase){
  case 0:
   ok=i2c_read(bar_addr,0xd0,b,1);
   mode=ok&&b[0]==0x58?280:ok&&b[0]==0x55&&bar_addr==0x77?180:0;
   if(mode){bar_phase=1;cal_off=0;bar_due=ms+10;return;}
   bar_phase=MS5611_RESET;return;
  case 1:{
   int total=mode==180?22:24;unsigned n=(unsigned)total-cal_off;if(n>8)n=8;
   ok=i2c_read(bar_addr,(uint8_t)((mode==180?0xaa:0x88)+cal_off),cal+cal_off,n);
   if(!ok)break;
   cal_off+=n;if(cal_off==(unsigned)total){if(!parse_cal())break;bar_phase=2;}return;
  }
  case 2: // Issue a conversion; the next call handles the result without blocking.
   if(i2c_write(bar_addr,0xf4,mode==180?0x2e:0x25)){bar_start=ms;bar_due=ms+10;bar_phase=3;return;}break;
  case 3:
   if(mode==280){
    if(i2c_read(bar_addr,0xf7,b,6)){
     if(bmp280_convert(b280,raw20(b+3),raw20(b),&s.pa,&s.temp)){
      // Approximate center of pressure conversion after temperature at oversampling x1.
      bar_stamp=ms;bar_observed=bar_start+5u;bar_new=true;
     }
     bar_phase=2;bar_due=ms+85;return;
    }
   }else if(i2c_read(bar_addr,0xf6,b,3)){ut=(uint16_t)be(b);bar_phase=4;return;}
   break;
  case 4: // BMP180 pressure conversion, OSS=1
   if(i2c_write(bar_addr,0xf4,0x74)){bar_start=ms;bar_due=ms+10;bar_phase=5;return;}break;
  case 5:
   if(i2c_read(bar_addr,0xf6,b,3)){
    const uint32_t up=raw24(b)>>7;
    if(bmp180_convert(b180,ut,up,1,&s.pa,&s.temp)){
     bar_stamp=ms;bar_observed=bar_start+4u;bar_new=true; // Middle of the 7.5 ms conversion.
    }
    bar_phase=2;bar_due=ms+75;return;
   }break;
  case MS5611_RESET:
   if(i2c_command(bar_addr,0x1e)){cal_off=0;bar_phase=MS5611_PROM;bar_due=ms+10;return;}
   break;
  case MS5611_PROM:
   if(!i2c_command_read(bar_addr,(uint8_t)(0xa0+2*cal_off),b,2))break;
   ms5611_prom[cal_off++]=(uint16_t)be(b);
   if(cal_off<8)return;
   if(!ms5611_prom_valid(ms5611_prom))break;
   mode=5611;bar_phase=MS5611_START_TEMP;return;
  case MS5611_START_TEMP:
   if(i2c_command(bar_addr,0x58)){bar_phase=MS5611_READ_TEMP;bar_due=ms+12;return;}
   break;
  case MS5611_READ_TEMP:
   if(i2c_command_read(bar_addr,0x00,b,3)){ut=raw24(b);bar_phase=MS5611_START_PRESSURE;return;}
   break;
  case MS5611_START_PRESSURE:
   if(i2c_command(bar_addr,0x48)){bar_start=ms;bar_phase=MS5611_READ_PRESSURE;bar_due=ms+12;return;}
   break;
  case MS5611_READ_PRESSURE:
   if(i2c_command_read(bar_addr,0x00,b,3)&&ms5611_convert(ms5611_prom,raw24(b),ut,&s.pa,&s.temp)){
    bar_stamp=ms;bar_observed=bar_start+5u;bar_new=true;
    bar_phase=MS5611_START_TEMP;bar_due=ms+50;return;
   }
   break;
 }
 bar_phase=0;mode=0;bar_new=false;bar_due=ms+(bar_addr==0x76?0:1500);bar_addr=bar_addr==0x76?0x77:0x76;
}
void aux_step(uint32_t ms){
 turn=!turn;if(turn)mag_step(ms);else baro_step(ms);
}
AuxSample aux_sample(uint32_t ms){
 AuxSample a=s;
 a.flags=(mag_new&&ms-mag_stamp<320?1u:0u)|(bar_new&&ms-bar_stamp<450?2u:0u);
 a.mag_ms=mag_observed;a.mag_read_ms=mag_stamp;a.baro_ms=bar_observed;a.baro_read_ms=bar_stamp;
 if(!(a.flags&1u))a.mag=(Vec){0};
 if(!(a.flags&2u)){a.pa=0;a.temp=0;}
 a.model=mode;return a;
}
