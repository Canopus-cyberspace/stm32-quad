(function (host) {
  'use strict';
  const commonJS=typeof module==='object';
  const binary=commonJS?require('./core-binary.js'):host.BenchCoreModule;
  if(!binary)throw new Error('缺少 C 算法模块 core-binary.js，请先构建 WebAssembly。');
  // WASI libc links these descriptors with stdio. The browser kernel has no file access.
  const unsupported=()=>52; // WASI ENOSYS
  const imports={wasi_snapshot_preview1:{fd_close:unsupported,fd_seek:unsupported,fd_write:unsupported}};
  function open(){
    const wasm=new WebAssembly.Instance(binary,imports).exports;
    return {wasm,io:new Float32Array(wasm.memory.buffer,wasm.bench_io(),64)};
  }
  const shared=open();
  const read=(io,offset,length)=>Array.from(io.subarray(offset,offset+length));
  const noMag=Array(10).fill(0);
  const identityAccel=[0,0,0,1,1,1];
  shared.wasm.bench_defaults();
  const gains=[0,3,6].map(offset=>read(shared.io,offset,3).map(v=>Number(v.toFixed(6))));
  const pidPolicy=read(shared.io,9,4).map(v=>Number(v.toFixed(6)));

  function flight(){
    const {wasm,io}=open();
    return {resetBoot:()=>wasm.bench_imu_boot_reset(),bootSample(rawAccel,gyro,cal,time,valid=true){
      io.set(rawAccel,0);io.set(gyro,3);io.set(cal??identityAccel,6);
      const ready=Boolean(wasm.bench_imu_boot_sample(time,valid));
      return {ready,gravity:read(io,0,3),gyro:read(io,3,3),samples:io[6]};
    },step({gyro,rawAccel,accelCal,goal,mag,cal,gains,level,resetMag,dt,base,time,magTime,closed,shapeIntegral,imuOnline=true,policy=pidPolicy}){
      io.set(gyro,0);io.set(rawAccel,3);io.set(goal,6);
      io.set(mag??[0,0,0],9);io.set(noMag,12);
      if(cal)io.set(cal,12);
      gains.forEach((row,i)=>io.set(row,22+3*i));
      if(level)io.set(level,31);
      io.set(accelCal??identityAccel,34);
      io.set(policy,40);
      const flags=(level?1:0)|(resetMag?2:0)|(mag?4:0)|(closed?8:0)|(shapeIntegral?16:0)|(imuOnline?0:32);
      wasm.bench_flight(dt,base,time,magTime,flags);
      const quality=io[9];
      return {
        pose:read(io,0,3),imu:read(io,3,3),
        gravity:{norm:io[6],cos:io[7],weight:io[8]},
        fusion:{flags:quality,innovation:quality&20?io[10]:null,trim:io[11]},
        control:{requested:read(io,12,3),allocated:read(io,15,3),derivative:read(io,18,3),integral:read(io,21,3),
          angleYawD:io[32]},
        pwm:read(io,24,4),duty:read(io,28,4),separateSum:io[33],verticalInput:io[34],verticalBias:io[35],imuStatus:io[36]
      };
    }};
  }
  function altitude(){
    const {wasm,io}=open();
    return {step(accel,dt,time,pressure,pressureTime,target,hold,initialBias){
      wasm.bench_altitude(accel,dt,time,pressure,pressureTime,target,hold,initialBias);
      return {height:io[0],rate:io[1],sigma:io[2],reference:io[3],pressureSigma:io[4],age:io[5]/1000,
        flags:io[6],imuBridges:io[7],bias:io[8],command:io[9],active:Boolean(io[10])};
    }};
  }
  const levelVerticalInput=accelZ=>shared.wasm.bench_level_vertical_input(accelZ);
  function receiver(){
    const {wasm,io}=open();
    const bytes=new Uint8Array(wasm.memory.buffer,wasm.bench_receiver_buffer(),256);
    return {step(time,permit,input){
      bytes.set(input);
      const status=wasm.bench_receiver_step(time,permit,input.length);
      return {status,goal:read(io,0,3),collective:io[3],channels:read(io,4,6)};
    }};
  }
  function createVerticalObserver(){
    const {wasm,io}=open();
    wasm.bench_observer(0,0,0);
    return {
      predict(accel,dt){wasm.bench_observer(1,accel,dt);},
      observe(height,interval=.1){return ['rejected','limited','valid'][wasm.bench_observer(2,height,interval)];},
      sample(){return {height:io[0],rate:io[1],bias:io[2],sigma:io[3],pressureSigma:io[4]};}
    };
  }
  function relativeHeight(pressure,reference){
    const v=shared.wasm.bench_relative_height(pressure,reference);
    return Number.isFinite(v)?v:null;
  }
  function calibratedMag(raw,cal){
    if(!raw||!cal)return raw;
    const {wasm,io}=shared;
    io.set(raw,0);io.set(noMag,3);io.set(cal,3);
    wasm.bench_calibrated_mag();
    return read(io,0,3);
  }
  function allocate(base,axes){
    const {wasm,io}=shared;
    io.set(axes,0);wasm.bench_allocate(base);
    return {allocated:read(io,0,3),duty:read(io,3,4)};
  }
  function pwmQuantize(duty){
    const {wasm,io}=shared;
    io.set(duty,0);wasm.bench_quantize();return read(io,0,4);
  }
  const state=()=>({q:[1,0,0,0],b:[0,0,0],gravity:{norm:1,cos:1,weight:0}});
  function attitudeOp(s,action,a,b,dt){
    const {wasm,io}=shared;
    io.set(s.q,0);io.set(s.b,4);io.set([s.gravity.weight,s.gravity.norm,s.gravity.cos],7);
    io.set(a,10);if(b)io.set(b,13);
    wasm.bench_attitude(action,dt);
    if(action<2){
      s.q=read(io,0,4);s.b=read(io,4,3);
      s.gravity={weight:io[7],norm:io[8],cos:io[9]};
    }
    return read(io,16,3);
  }
  const levelAttitude=(s,a)=>attitudeOp(s,0,a,null,0);
  const fuse=(s,g,a,dt)=>attitudeOp(s,1,g,a,dt);
  const attitudeRates=(s,g)=>attitudeOp(s,2,g,null,0);
  function pidOp(s,g,action,dt,enabled,inputs){
    const {wasm,io}=shared;
    io.set(g,0);io.set([s.i,s.d,s.error??0,s.request??0,s.reference??0,s.weight??1,s.started?1:0],3);
    io.set(inputs,10);
    const result=wasm.bench_pid(action,dt,enabled);
    [s.i,s.d,s.error,s.request,s.reference,s.weight,s.started]=read(io,3,7);
    return result;
  }
  const pid=(s,g,target,actual,rate,dt,yaw)=>pidOp(s,g,0,dt,yaw,[target,actual,rate]);
  const pidFeedback=(s,ki,allocated,dt,enabled)=>pidOp(s,[0,ki,0],1,dt,enabled,[allocated]);
  const api={gains,pidPolicy,flight,altitude,levelVerticalInput,receiver,relativeHeight,calibratedMag,allocate,pwmQuantize,state,levelAttitude,fuse,
    attitudeRates,pid,pidFeedback,createVerticalObserver};
  if(commonJS)module.exports=api;else host.BenchCore=api;
})(globalThis);
