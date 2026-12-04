#include "bench_aux.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const Bmp180 a={.ac1=408,.ac2=-72,.ac3=-14383,.ac4=32741,.ac5=32757,.ac6=23153,.b1=6190,.b2=4,.mb=-32768,.mc=-8711,.md=2868};
static const Bmp280 b={.t1=27504,.t2=26435,.t3=-1000,.p1=36477,.p2=-10685,.p3=3024,.p4=2855,.p5=140,.p6=-7,.p7=15500,.p8=-14600,.p9=6000};
static const uint16_t ms5611[]={0,40127,36924,23317,23282,33464,28312,0};
static unsigned chosen,clock_ms,conversion_ms,read_ms;static bool present=true;static uint8_t command;
static unsigned mag_trigger,mag_read,mag_wait,mag_count;static bool mag_pending;
static uint8_t ms_address=0x77;
static unsigned reset_ms,adc_ms;
bool i2c_command(uint8_t addr,uint8_t code){
 if(!present||chosen!=5611||addr!=ms_address)return false;
 assert(code==0x1e||code==0x58||code==0x48);
 if(code==0x1e)reset_ms=clock_ms;
 else {assert(clock_ms-reset_ms>=10);adc_ms=clock_ms;}
 if(code==0x48)conversion_ms=clock_ms;
 command=code;return true;
}
bool i2c_command_read(uint8_t addr,uint8_t reg,uint8_t*out,unsigned n){
 if(!present||chosen!=5611||addr!=ms_address)return false;
 if(reg>=0xa0&&reg<=0xae&&n==2){
  assert(command==0x1e&&clock_ms-reset_ms>=10);
  uint16_t word=ms5611[(reg-0xa0)/2];out[0]=word>>8;out[1]=word;return true;
 }
 if(reg==0&&n==3){
  assert((command==0x58||command==0x48)&&clock_ms-adc_ms>=12);
  uint32_t raw=command==0x58?8569150:9085466;
  if(command==0x48)read_ms=clock_ms;
  out[0]=raw>>16;out[1]=raw>>8;out[2]=raw;return true;
 }
 return false;
}
bool i2c_write(uint8_t addr,uint8_t reg,uint8_t value){
 if(!present)return false;
 if(addr==0x1e){
  if(reg<2)return true;
  if(reg!=2||value!=1)return false;
  assert(!mag_pending);
  mag_trigger=clock_ms;mag_pending=true;
  return true;
 }
 if(addr!=(chosen==180?0x77:0x76)||reg!=0xf4)return false;
 command=value;
 if(value==0x74||value==0x25)conversion_ms=clock_ms;
 return true;
}
bool i2c_read(uint8_t addr,uint8_t reg,uint8_t*out,unsigned n){
 if(!present)return false;
 if(addr==0x1e){
  if(reg==0x0a&&n==3){memcpy(out,"H43",3);return true;}
  if(reg==0x09&&n==1){
   assert(mag_pending&&clock_ms-mag_trigger>=10);
   out[0]=clock_ms-mag_trigger>=20;
   if(!out[0])mag_wait++;
   return true;
  }
  if(reg==0x03&&n==6){
   assert(mag_pending&&clock_ms-mag_trigger>=30);
   mag_pending=false;mag_count++;mag_read=clock_ms;
   const uint8_t v[]={0x04,0x42,0xfe,0x4c,0x02,0x21};memcpy(out,v,6);
   return true;
  }
  return false;
 }
 if(chosen==5611)return false;
 if(addr!=(chosen==180?0x77:0x76))return false;
 if(reg==0xd0&&n==1){out[0]=chosen==180?0x55:0x58;return true;}
 if(chosen==180&&reg>=0xaa&&reg<=0xbf){
  const int word[]={a.ac1,a.ac2,a.ac3,a.ac4,a.ac5,a.ac6,a.b1,a.b2,a.mb,a.mc,a.md};
  unsigned at=reg-0xaa;
  for(unsigned i=0;i<n;i++,at++)out[i]=(uint16_t)word[at/2]>>(at%2?0:8);
  return true;
 }
 if(chosen==280&&reg>=0x88&&reg<=0x9f){
  const int word[]={b.t1,b.t2,b.t3,b.p1,b.p2,b.p3,b.p4,b.p5,b.p6,b.p7,b.p8,b.p9};
  unsigned at=reg-0x88;
  for(unsigned i=0;i<n;i++,at++)out[i]=(uint16_t)word[at/2]>>(at%2?8:0);
  return true;
 }
 if(chosen==180&&reg==0xf6&&n==3){
  unsigned raw=command==0x2e?27898u<<8:command==0x74?47686u<<7:0;
  if(command==0x74)read_ms=clock_ms;
  out[0]=raw>>16;out[1]=raw>>8;out[2]=raw;return raw>0;
 }
 if(chosen==280&&reg==0xf7&&n==6&&command==0x25){
  read_ms=clock_ms;
  uint32_t p=415148u<<4,t=519888u<<4;
  out[0]=p>>16;out[1]=p>>8;out[2]=p;out[3]=t>>16;out[4]=t>>8;out[5]=t;return true;
 }
 return false;
}
int main(int argc,char**argv){
 chosen=argc>1?(unsigned)atoi(argv[1]):180;assert(chosen==180||chosen==280||chosen==5611);
 if(argc>2)ms_address=0x76;
 float pa,temp;assert(bmp180_convert(a,27898,23843,0,&pa,&temp));
 assert(fabsf(temp-15)<.001f&&fabsf(pa-69964)<1.1f);
 assert(bmp280_convert(b,519888,415148,&pa,&temp));
 assert(fabsf(temp-25.08f)<.02f&&fabsf(pa-100653.25f)<.1f);
 assert(ms5611_prom_valid(ms5611));
 uint16_t corrupt[8];memcpy(corrupt,ms5611,sizeof corrupt);corrupt[3]^=1;assert(!ms5611_prom_valid(corrupt));
 assert(ms5611_convert(ms5611,9085466,8569150,&pa,&temp));
 assert(fabsf(temp-20.07f)<.01f&&pa==100009.f);
 assert(ms5611_convert(ms5611,9085466,7500000,&pa,&temp));
 assert(fabsf(temp+21.29f)<.01f&&pa==91910.f);
 assert(!ms5611_convert(ms5611,0xffffff,8569150,&pa,&temp));
 Bmp280 invalid=b;invalid.p1=0;assert(!bmp280_convert(invalid,519888,415148,&pa,&temp));
 const uint8_t overflow[]={0xf0,0,0,0,0,0};Vec vec;
 assert(!decode_hmc(overflow,&vec));
 AuxSample s={0};
 for(clock_ms=0;clock_ms<=1500;clock_ms+=5){
  aux_step(clock_ms);
  s=aux_sample(clock_ms);
  if((s.flags&1u)&&s.mag_read_ms==clock_ms){
   assert(s.mag_read_ms==mag_read&&s.mag_ms==mag_trigger+3u);
  }
  if((s.flags&2u)&&s.baro_read_ms==clock_ms){
   assert(s.baro_read_ms==read_ms&&read_ms-conversion_ms>=10);
   assert(s.baro_ms==conversion_ms+(chosen==180?4u:5u));
  }
 }
 assert(s.flags==3&&s.model==chosen);
 assert(mag_count>=19&&mag_wait>=mag_count);
 assert(fabsf(s.mag.x-100)<.001f&&fabsf(s.mag.y-50)<.001f&&fabsf(s.mag.z+40)<.01f);
 assert(chosen==5611?s.pa==100009.f:chosen==280?fabsf(s.pa-100653.25f)<.1f:fabsf(s.pa-69964.f)<100.f);
 present=false;for(unsigned ms=1505;ms<=2050;ms+=5)aux_step(ms);
 assert(aux_sample(2050).flags==0);
 printf("HMC5883L axes and overflow, barometer model %u identification, compensation, asynchronous reads, and unplug passed.\n",chosen);
}
