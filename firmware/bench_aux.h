#pragma once
#include "core.h"

typedef struct {uint16_t ac4,ac5,ac6;int16_t ac1,ac2,ac3,b1,b2,mb,mc,md;} Bmp180;
typedef struct {uint16_t t1,p1;int16_t t2,t3,p2,p3,p4,p5,p6,p7,p8,p9;} Bmp280;
typedef struct {Vec mag; float pa,temp; uint32_t mag_ms,mag_read_ms,baro_ms,baro_read_ms; unsigned flags,model;} AuxSample;
bool bmp180_convert(Bmp180 c,uint32_t ut,uint32_t up,unsigned oss,float *pa,float *temp);
bool bmp280_convert(Bmp280 c,uint32_t ut,uint32_t up,float *pa,float *temp);
bool ms5611_prom_valid(const uint16_t prom[8]);
bool ms5611_convert(const uint16_t prom[8],uint32_t pressure_adc,uint32_t temp_adc,float *pa,float *temp);
bool decode_hmc(const uint8_t b[6],Vec *value);
void aux_step(uint32_t ms);
AuxSample aux_sample(uint32_t ms);
