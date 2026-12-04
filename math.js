(function (host) {
  'use strict';
  const rad=Math.PI/180,gravity=9.80665,clamp=(x,l,h)=>Math.min(h,Math.max(l,x)),wrap=x=>((x+180)%360+360)%360-180;
  const Core=typeof module==='object'?require('./c-core.js'):host.BenchCore;
  const {gains,state,levelAttitude,fuse,attitudeRates,pid,pidFeedback,allocate,pwmQuantize,
    calibratedMag,relativeHeight,createVerticalObserver}=Core;
  const zeros=()=>[0,0,0];
  function receiverFrame(switchValue,flags=0){
    const frame=Array(25).fill(0);
    frame[0]=0x0f;frame[23]=flags;
    const channels=[1240,992,172,992,switchValue,992];
    channels.forEach((value,channel)=>{
      for(let bit=0;bit<11;bit++){
        const position=channel*11+bit;
        frame[1+Math.floor(position/8)]|=((value>>bit)&1)<<(position%8);
      }
    });
    return frame;
  }
  function receiverReplayInput(ms){
    const permit=ms<1350||ms>=1400;
    if(ms%10||ms>=900&&ms<1040)return {permit,bytes:[]};
    const low=ms>=160&&ms<250||ms>=700&&ms<770||ms>=1180&&ms<1250;
    const sw=ms<160?(ms%20===0?1290:1310):low?172:1800;
    const frame=receiverFrame(sw);
    return {permit,bytes:ms===500?[...receiverFrame(sw,8),...frame]:frame};
  }
  function receiverReplay(){
    const model=Core.receiver(),trace=[];
    for(let ms=0;ms<=1600;ms+=5){
      const {permit,bytes}=receiverReplayInput(ms);
      const result=model.step(ms,permit,bytes);
      trace.push({t:ms/1000,status:result.status});
    }
    return trace;
  }
  const demoMagCal=[9,-6,4,1.12,.88,1.04,Math.hypot(27,34),.13,-.09,.10];
  const symmetric=(x,y,z,xy=0,xz=0,yz=0)=>[[x,xy,xz],[xy,y,yz],[xz,yz,z]];
  const dot=(a,b)=>a.reduce((sum,x,i)=>sum+x*b[i],0);
  const matVec=(matrix,v)=>matrix.map(row=>dot(row,v));
  const demoShape=symmetric(...demoMagCal.slice(3,6),...demoMagCal.slice(7));
  const demoInverse=[[1,0,0],[0,1,0],[0,0,1]].map(axis=>solve(demoShape,axis));
  const distortedMag=m=>matVec(demoInverse,m).map((v,i)=>v+demoMagCal[i]);
  function eigenSymmetric(matrix){
    const vectors=[[1,0,0],[0,1,0],[0,0,1]],a=matrix.map(row=>row.slice());
    for(let k=0;k<18;k++){
      const [p,q]=[[0,1],[0,2],[1,2]].reduce((best,pair)=>Math.abs(a[pair[0]][pair[1]])>Math.abs(a[best[0]][best[1]])?pair:best);
      const app=a[p][p],aqq=a[q][q],apq=a[p][q];
      if(Math.abs(apq)<1e-12)break;
      const theta=.5*Math.atan2(2*apq,aqq-app),c=Math.cos(theta),s=Math.sin(theta);
      for(let i=0;i<3;i++){
        if(i!==p&&i!==q){
          const x=a[i][p],y=a[i][q];
          a[i][p]=a[p][i]=c*x-s*y;a[i][q]=a[q][i]=s*x+c*y;
        }
        const x=vectors[i][p],y=vectors[i][q];vectors[i][p]=c*x-s*y;vectors[i][q]=s*x+c*y;
      }
      a[p][p]=c*c*app-2*c*s*apq+s*s*aqq;
      a[q][q]=s*s*app+2*c*s*apq+c*c*aqq;
      a[p][q]=a[q][p]=0;
    }
    return {values:a.map((row,i)=>row[i]),vectors};
  }
  function fitMagEllipsoid(rows,origin,unit,weights){
    const normal=Array.from({length:9},()=>Array(9).fill(0)),rhs=Array(9).fill(0);
    for(const [n,row] of rows.entries()){
      const w=weights?.[n]??1;
      for(let i=0;i<9;i++){
        rhs[i]+=w*row[i];
        for(let j=0;j<=i;j++)normal[i][j]+=w*row[i]*row[j];
      }
    }
    for(let i=0;i<9;i++)for(let j=0;j<i;j++)normal[j][i]=normal[i][j];
    const fit=solve(normal,rhs);
    if(!fit)return null;
    const [a,b,c,xy,xz,yz,...linear]=fit,shape=symmetric(a,b,c,xy,xz,yz);
    const center=solve(shape,linear.map(x=>-.5*x));
    if(!center)return null;
    const offset=center.map((x,i)=>x*unit+origin[i]);
    if(!offset.every(x=>Math.abs(x)<=145))return null;
    const radius=1+dot(center,matVec(shape,center));
    const {values,vectors}=eigenSymmetric(shape.map(row=>row.map(x=>x/radius)));
    if(!values.every(x=>Number.isFinite(x)&&x>0))return null;
    const roots=values.map(Math.sqrt),field=roots.reduce((sum,v)=>sum+unit/(3*v),0);
    const scales=roots.map(x=>x*field/unit);
    if(field<15||field>115||!scales.every(x=>x>=.35&&x<=3))return null;
    // Symmetric positive-definite square root: the ellipsoid has no heading alignment reference.
    const correction=vectors.map(row=>vectors.map(col=>row.reduce((sum,v,i)=>sum+v*col[i]*scales[i],0)));
    return [...offset,...correction.map((row,i)=>row[i]),field,correction[0][1],correction[0][2],correction[1][2]];
  }
  function magFit(samples){
    if(samples.length<40||samples.some(a=>a.length!==3||!a.every(Number.isFinite)))throw new Error('需要至少 40 组有效磁场样本。');
    const ordered=values=>values.sort((a,b)=>a-b),quantile=(values,f)=>values[Math.floor((values.length-1)*f)];
    const columns=[0,1,2].map(i=>ordered(samples.map(a=>a[i])));
    const origin=columns.map(col=>quantile(col,.5));
    const unit=columns.reduce((sum,col)=>sum+quantile(col,.90)-quantile(col,.10),0)/6;
    if(unit<4)throw new Error('磁场变化量不足，请围绕不同轴慢慢翻转。');
    const rows=samples.map(a=>{
      const [x,y,z]=a.map((v,i)=>(v-origin[i])/unit);
      return [x*x,y*y,z*z,2*x*y,2*x*z,2*y*z,x,y,z];
    });
    const octant=([x,y,z])=>(x>0?1:0)+(y>0?2:0)+(z>0?4:0);
    const residuals=p=>samples.map(a=>Math.abs(Math.hypot(...calibratedMag(a,p))/p[6]-1));
    let params=null,score=Infinity,seed=0x5583;
    for(let trial=0;trial<=48;trial++){
      const sample=new Set();
      if(trial)while(sample.size<12){seed=(Math.imul(seed,1664525)+1013904223)>>>0;sample.add(Math.floor(rows.length*seed/4294967296));}
      const candidate=fitMagEllipsoid(trial?[...sample].map(i=>rows[i]):rows,origin,unit);
      if(!candidate)continue;
      const errors=ordered(residuals(candidate)),loss=quantile(errors,.5)+.25*quantile(errors,.75);
      if(loss<score){score=loss;params=candidate;}
      if(score<1e-7)break;
    }
    if(!params)throw new Error('无法拟合可信的三维磁场，请增加翻转方向并重采。');
    for(let k=0;k<3;k++){
      const errors=residuals(params),limit=clamp(4*quantile(ordered(errors.slice()),.5)+.01,.045,.12);
      const inliers=rows.map((row,i)=>({row,i})).filter(({i})=>errors[i]<=limit);
      const bins=inliers.map(({i})=>octant(calibratedMag(samples[i],params))),counts=Array(8).fill(0);
      for(const bin of bins)counts[bin]++;
      const fitted=fitMagEllipsoid(inliers.map(x=>x.row),origin,unit,bins.map(bin=>1/Math.sqrt(counts[bin])));
      if(fitted)params=fitted;
    }
    const errors=residuals(params),indices=samples.flatMap((_,i)=>errors[i]<=.10?[i]:[]);
    const inliers=indices.map(i=>samples[i]);
    if(inliers.length<Math.max(40,Math.ceil(.75*samples.length)))throw new Error('有效样本不足。请远离磁铁、钢件与通电电机后重采。');
    const corrected=inliers.map(a=>calibratedMag(a,params).map(x=>x/params[6])),counts=Array(8).fill(0);
    for(const a of corrected)if(a.every(x=>Math.abs(x)>.12))counts[octant(a)]++;
    const coverage=counts.filter(n=>n>=2).length;
    if(coverage<8)throw new Error(`稳定样本只覆盖 ${coverage}/8 个方向区间，请增加斜向翻转。`);
    const magnitudes=inliers.map(a=>Math.hypot(...a)),average=magnitudes.reduce((a,b)=>a+b,0)/inliers.length;
    const rms=Math.sqrt(corrected.reduce((sum,a)=>sum+(Math.hypot(...a)-1)**2,0)/inliers.length);
    const rawRms=Math.sqrt(magnitudes.reduce((sum,n)=>sum+(n/average-1)**2,0)/inliers.length);
    if(rms>.045)throw new Error('磁场拟合残差过大，请在稳定磁场中重采。');
    const points=indices.map((index,i)=>({
      index,raw:100*(magnitudes[i]/average-1),corrected:100*(Math.hypot(...corrected[i])-1)
    }));
    return {params,coverage,rms,rawRms,used:inliers.length,points};
  }
  function demoMagSamples(withOutliers=false){
    const samples=Array.from({length:144},(_,i)=>{
      const z=1-2*(i+.5)/144, phi=i*Math.PI*(3-Math.sqrt(5)), r=Math.sqrt(1-z*z);
      return distortedMag([r*Math.cos(phi),r*Math.sin(phi),z].map(v=>v*demoMagCal[6]));
    });
    if(withOutliers)for(let i=0;i<12;i++)samples.push([68+i,-55-2*i,73+i]);
    return samples;
  }
  const mix=(base,axes)=>allocate(base,axes).duty;
  function solve(A,b){
    A=A.map((r,i)=>[...r,b[i]]);
    for(let i=0;i<b.length;i++){
      let k=i;for(let j=i+1;j<b.length;j++)if(Math.abs(A[j][i])>Math.abs(A[k][i]))k=j;
      if(!(Math.abs(A[k][i])>=1e-10))return null;
      [A[i],A[k]]=[A[k],A[i]];const d=A[i][i];A[i]=A[i].map(x=>x/d);
      for(let j=0;j<A.length;j++)if(j!==i){const a=A[j][i];A[j]=A[j].map((x,k)=>x-a*A[i][k]);}
    }
    return A.map(r=>r.at(-1));
  }
  // (ax-bx)^2 sx^2 + ... = 1; analytic Jacobian, least squares,
  // damped Gauss-Newton. Positive scales parameterized by log(scale).
  function accelFit(samples){
    if(samples.length!==6||samples.some(a=>a.length!==3||a.some(x=>!Number.isFinite(x))))throw new Error('需要六组有效的静置样本。');
    let p=[0,0,0,0,0,0], trace=[];
    const residual=(a,p)=>a.reduce((v,x,i)=>v+((x-p[i])*Math.exp(p[i+3]))**2,0)-1;
    const rms=p=>Math.sqrt(samples.reduce((s,a)=>s+residual(a,p)**2,0)/samples.length);
    for(let k=0;k<20;k++){
      const old=rms(p);trace.push(old);if(old<1e-8)break;
      const H=Array.from({length:6},()=>Array(6).fill(0)),g=Array(6).fill(0);
      for(const a of samples){
        const delta=a.map((x,i)=>x-p[i]),s2=delta.map((_,i)=>Math.exp(2*p[i+3]));
        const J=[...delta.map((x,i)=>-2*x*s2[i]),...delta.map((x,i)=>2*x*x*s2[i])];
        const e=residual(a,p);
        for(let i=0;i<6;i++){g[i]-=J[i]*e;for(let j=0;j<6;j++)H[i][j]+=J[i]*J[j];}
      }
      const update=solve(H,g);
      if(!update)throw new Error('样本不足以解算，请采集六个不同朝向。');
      let stride=1,found=false;
      while(stride>1/128){const v=p.map((x,i)=>x+stride*update[i]);if(rms(v)<old){p=v;found=true;break;}stride*=.5;}
      if(!found)break;
    }
    const params=[...p.slice(0,3),...p.slice(3).map(Math.exp)];
    if(rms(p)>.03||params.some((x,i)=>i<3?Math.abs(x)>.45:x<.65||x>1.45))throw new Error('结果超出校准范围；请重采六面。');
    return {params,trace,rms:rms(p)};
  }
  const magCompareDelay=.05;
  const simAccelBias=[.075,-.041,.09],simAccelScale=[.94,1.07,.97];
  const simAccelCal=[...simAccelBias,...simAccelScale];
  const simGyroZero=[.35,-.22,.40];
  function bootFixture(core,rawLevel,cal){
    core.resetBoot();
    for(let ms=0;ms<=1500;ms+=5){
      if(core.bootSample(rawLevel,simGyroZero,cal,ms).ready)return;
    }
    throw new Error('虚拟静置样本未能完成 IMU 校准');
  }
  function magCompareTarget(elapsed){
    const t=Math.max(0,elapsed-2);
    return [22*Math.sin(1.4*t),20*Math.sin(1.8*t),110*Math.sin(2.8*t)];
  }
  const pwmFramePeriod=.020;
  function createSim(compareMagTiming=false,pwmPeriod=pwmFramePeriod,{shapeIntegral=true,policy,seed=20261124}={}){
    const noise=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296-.5;};
    let attitude=zeros(),rate=zeros(),elapsed=0,duty=[.45,.45,.45,.45],priorCal,priorAccel,leveled=false;
    let latchedPwm=[1090,1090,1090,1090],nextFrame=0,nextMag=.8,pending=null,magSample=null;
    const core=Core.flight(),shadow=compareMagTiming?Core.flight():null;
    function advancePlant(pwm,dt,end,wind,rollLoad){
      if(dt<=0)return;
      duty=duty.map((v,i)=>v+((pwm[i]-1000)/200-v)*dt/(.065+dt));
      const [a0,a1,a2,a3]=duty,torque=[a0-a1-a2+a3,a0+a1-a2-a3,-a0+a1-a2+a3];
      rate=rate.map((v,i)=>v+(torque[i]*(i===2?145:390)-v*(i===2?1.2:2.2)+
        (i===0?wind:wind*.28)*Math.sin(end*2+i)+(i===0?rollLoad:0))*dt);
      attitude=attitude.map((v,i)=>i===2?wrap(v+rate[i]*dt):clamp(v+rate[i]*dt,-75,75));
    }
    return {step(dt,target,pg,intensity,wind,closed,cal,magCal=demoMagCal,disturbed=false,base=.45,load=0,rollLoad=0,
      verticalAcceleration=0,imuOnline=true){
      cal??=simAccelCal;
      const start=elapsed;
      elapsed+=dt;
      const [roll,pitch]=attitude.map(v=>v*rad),[dr,dp,dy]=rate;
      const yawBias=disturbed==='longOffline'?3.55:1.05;
      const gyro=[dr-dy*Math.sin(pitch),dp*Math.cos(roll)+dy*Math.cos(pitch)*Math.sin(roll),
        -dp*Math.sin(roll)+dy*Math.cos(pitch)*Math.cos(roll)].map((v,i)=>clamp(v+simGyroZero[i]+(i===2?yawBias:.08)+intensity*noise()*.42,-500.27,500.25));
      const up=[-Math.sin(pitch),Math.sin(roll)*Math.cos(pitch),Math.cos(roll)*Math.cos(pitch)];
      const needsLevel=!leveled||priorAccel!==cal,resetMag=needsLevel||priorCal!==magCal;
      const sensorReading=(x,i)=>x/simAccelScale[i]+simAccelBias[i];
      const level=needsLevel?up.map(sensorReading):null;
      if(needsLevel){
        bootFixture(core,level,cal);
        if(shadow)bootFixture(shadow,level,cal);
        leveled=true;priorAccel=cal;
      }
      if(resetMag){priorCal=magCal;magSample=pending=null;}
      const force=up.map(x=>x*(1+verticalAcceleration/gravity));
      if(load){
        const c=Math.cos(load*rad),s=Math.sin(load*rad),[x,,z]=force;
        force[0]=x*c+z*s;force[2]=z*c-x*s;
      }
      const raw=force.map((x,i)=>clamp(sensorReading(x,i)+intensity*noise()*.003,-4,4-1/8192));
      const truth=attitude.slice(),mag=bodyMag(truth,disturbed),time=Math.round(elapsed*1000);
      if(!mag){magSample=pending=null;}
      if(elapsed>=nextMag-1e-9){
        nextMag+=.07*Math.max(1,1+Math.floor((elapsed-nextMag)/.07));
        if(mag)pending={raw:mag,time,delivery:elapsed+(shadow?magCompareDelay:0)};
      }
      if(pending&&elapsed>=pending.delivery-1e-9){magSample={...pending,arrival:time};pending=null;}
      const input={gyro,rawAccel:raw,accelCal:cal,goal:target,mag:magSample?.raw,cal:magCal,gains:pg,level,resetMag,dt,base,time,
        magTime:magSample?.time??0,closed,shapeIntegral,imuOnline,policy};
      const result=core.step(input);
      const arrival=shadow?.step({...input,magTime:magSample?.arrival??0});
      const pwmCommand=result.pwm,pwmSum=pwmCommand.reduce((sum,x)=>sum+x,0);
      const idealSum=result.duty.reduce((sum,x)=>sum+1000+200*x,0);
      // Commands overwrite the preloads. The plant only sees the latched PWM frame.
      const wait=pwmPeriod>0?Math.max(0,nextFrame*pwmPeriod-start):0;
      const pwmLatched=wait<dt-1e-9;
      if(pwmLatched){
        advancePlant(latchedPwm,wait,start+wait,wind,rollLoad);
        latchedPwm=pwmCommand;
        if(pwmPeriod>0)nextFrame=Math.ceil((elapsed-1e-9)/pwmPeriod);
      }
      advancePlant(latchedPwm,pwmLatched?dt-wait:dt,elapsed,wind,rollLoad);
      return {t:elapsed,pose:result.pose,goal:target.slice(),truth,raw,gyro,pwm:latchedPwm,status:0,ch:[],mag,
        verticalInput:result.verticalInput,verticalBias:result.verticalBias,imuStatus:result.imuStatus,
        fusion:{...result.fusion,t:elapsed,imu:result.imuStatus&1?result.imu[2]:null,fused:result.imuStatus&1?result.pose[2]:null,
          delay:shadow?magCompareDelay*1000:null,arrivalYaw:arrival?.imuStatus&1?arrival.pose[2]:null},
        control:{...result.control,t:elapsed,base,quantization:[pwmSum-idealSum,result.separateSum-idealSum],pwmCommand,pwmLatched},
        gravity:{t:elapsed,norm:result.gravity.norm,angle:Math.acos(clamp(result.gravity.cos,-1,1))/rad,weight:result.gravity.weight}};
    }};
  }
  function gravityFrame(line){
    const fields=line.trim().split(',');
    if(fields[0]!=='G'||fields.length!==5||fields.slice(1).some(x=>x.trim()===''))return null;
    const [ms,norm,angle,weight]=fields.slice(1).map(Number);
    if(!Number.isFinite(ms)||ms<0||!(norm>=0&&norm<=7.1)||!(angle>=0&&angle<=180)||!(weight>=0&&weight<=1))return null;
    return {t:ms/1000,norm,angle,weight};
  }
  function altitudeFrame(line){
    const fields=line.trim().split(',');
    if(fields[0]!=='Z'||fields.length<8||fields.length>11||fields.slice(1).some(x=>x.trim()===''))return null;
    const [ms,flags,height,rate,sigma,age,reference,pressureSigma=null,pressureDelay=null,imuBridges=null]=fields.slice(1).map(Number);
    if(!Number.isInteger(ms)||ms<0||!Number.isInteger(flags)||flags<0||flags>63||
       ![height,rate,sigma].every(Number.isFinite)||Math.abs(height)>22000||sigma<0||!Number.isInteger(age)||age<0||
       (flags&1?!(reference>=28000&&reference<=115000):flags!==0||reference!==0)||
       (flags&2&&age>3000)||(flags&4&&(!(flags&2)||age>350))||
       (flags&16&&!(flags&2))||(flags&32&&flags&2)||
       (imuBridges!==null&&(!Number.isInteger(imuBridges)||imuBridges<0||imuBridges>0xffffffff))||
       (pressureSigma!==null&&!(pressureSigma>=0&&pressureSigma<=.401))||
       (pressureDelay!==null&&(!Number.isInteger(pressureDelay)||pressureDelay<0||pressureDelay>0xffffffff)))return null;
    return {t:ms/1000,flags,height,rate,sigma,age:age/1000,reference,pressureSigma,pressureDelay,imuBridges};
  }
  function controlFrame(line){
    const fields=line.trim().split(',');
    if(fields[0]!=='U'||![9,12,15].includes(fields.length)||fields.slice(1).some(x=>x.trim()===''))return null;
    const [ms,base,...axes]=fields.slice(1).map(Number);
    if(!Number.isFinite(ms)||ms<0||!(base>=0&&base<=1)||!axes.slice(0,6).every(x=>Math.abs(x)<=.601)||
       !axes.slice(6,9).every(x=>Math.abs(x)<=200)||!axes.slice(9).every(x=>Math.abs(x)<=.2201))return null;
    return {t:ms/1000,base,requested:axes.slice(0,3),allocated:axes.slice(3,6),derivative:axes.length>=9?axes.slice(6,9):null,integral:axes.length===12?axes.slice(9):null};
  }
  function fusionFrame(line){
    const fields=line.trim().split(',');
    if(fields[0]!=='F'||fields.length<6||fields.length>8||fields.slice(1).some(x=>x.trim()===''))return null;
    const [ms,flags,imu,fused,innovation,trim=null,delay=null]=fields.slice(1).map(Number);
    if(![ms,flags,imu,fused,innovation].every(Number.isFinite)||ms<0||!Number.isInteger(flags)||flags<0||flags>63||
       [imu,fused,innovation].some(v=>Math.abs(v)>180)||(trim!==null&&!(Math.abs(trim)<=4))||
       (delay!==null&&(!Number.isInteger(delay)||delay<0||delay>0xffffffff))||
       ((flags&32)&&((flags&31)!==7||trim===null)))return null;
    return {t:ms/1000,flags,imu,fused,innovation:flags&20?innovation:null,trim,delay};
  }
  function telemetry(line){
    const fields=line.trim().split(',');if(fields[0]!=='T'||fields.length!==25||fields.slice(1).some(x=>x===''))return null;
    const a=fields.slice(1).map(Number);if(!a.every(Number.isFinite)||a[0]<0||!Number.isInteger(a[1])||a[1]<0||a[1]>255)return null;
    return {t:a[0]/1000,status:a[1],pose:a.slice(2,5),raw:a.slice(5,8),gyro:a.slice(8,11),goal:a.slice(11,14),pwm:a.slice(14,18),ch:a.slice(18,24)};
  }
  function sppFrameDecoder(){
    const lengths=new Map([[0x01,13],[0x02,14],[0x03,7]]);
    let pending=new Uint8Array(0);
    return bytes=>{
      const data=new Uint8Array(pending.length+bytes.length);
      data.set(pending);data.set(bytes,pending.length);
      const frames=[];
      let start=0;
      while(start+1<data.length){
        if(data[start]!==0xaa||data[start+1]!==0xff){start++;continue;}
        if(start+4>data.length)break;
        const id=data[start+2],length=data[start+3];
        if(length!==lengths.get(id)){start++;continue;}
        const end=start+4+length;
        if(end+2>data.length)break;
        let sum=0,add=0;
        for(let i=start;i<end;i++){sum=(sum+data[i])&255;add=(add+sum)&255;}
        if(sum!==data[end]||add!==data[end+1]){start++;continue;}
        frames.push({id,payload:data.slice(start+4,end)});
        start=end+2;
      }
      pending=data.slice(start);
      return frames;
    };
  }
  function sensorFrame(line){
    const fields=line.trim().split(',');
    if(fields[0]!=='S'||fields.length!==9||fields.slice(1).some(x=>x===''))return null;
    const [ms,flags,x,y,z,p,t,model]=fields.slice(1).map(Number);
    if(![ms,flags,x,y,z,p,t,model].every(Number.isFinite)||ms<0||!Number.isInteger(flags)||flags<0||flags>3||![0,180,280,5611].includes(model))return null;
    if((flags&2)&&(p<28000||p>115000||t< -45||t>90||model===0))return null;
    return {t:ms/1000,mag:flags&1?[x,y,z]:null,pa:flags&2?p:null,temp:flags&2?t:null,model};
  }
  function heading(m,roll,pitch,declination=0){
    if(!m||![...m,roll,pitch,declination].every(Number.isFinite))return null;
    const [x,y,z]=m,r=roll*rad,p=pitch*rad;
    const hx=x*Math.cos(p)+(y*Math.sin(r)+z*Math.cos(r))*Math.sin(p),hy=y*Math.cos(r)-z*Math.sin(r);
    return Math.hypot(hx,hy)<.3?null:((Math.atan2(-hy,hx)/rad+declination)%360+360)%360;
  }
  const pressureForHeight=(height,reference)=>reference*(1-height/44330)**(1/.190294957);
  function bodyMag(pose,disturbed){
    if(disturbed==='offline'||disturbed==='longOffline')return null;
    const [r,p,y]=pose.map(v=>v*rad),angle=y-(disturbed==='direction'?28*rad:0);
    const gx=27*Math.cos(angle),gy=-27*Math.sin(angle),gz=34;
    const ax=gx*Math.cos(p)-gz*Math.sin(p),az=gx*Math.sin(p)+gz*Math.cos(p);
    return distortedMag([ax+(disturbed===true||disturbed==='strength'?80:0),gy*Math.cos(r)+az*Math.sin(r),az*Math.cos(r)-gy*Math.sin(r)]);
  }
  const pressureAt=(height,t)=>pressureForHeight(height,101325)+.6*Math.sin(t*8);
  function demoSensors(frame,altitude){
    return {t:frame.t,mag:frame.mag===undefined?bodyMag(frame.truth,false):frame.mag,pa:pressureAt(altitude,frame.t),
      temp:24+.32*Math.sin(frame.t*.15)-altitude*.0065,model:280};
  }
  const altitudeCeiling=120,baroPeriod=.1,baroBridgeLimit=3;
  function createAltitude(){
    let time=0,nextSample=0,lastCapture=-baroPeriod,pressureDelay=0,stamp=0,arrivalStamp=0;
    let truth=0,velocity=0,baroHeight=0,thrust=0,pa=null,noiseSeed=401,acceleration=.095,rejectedSamples=0;
    let initialBias;
    const observer=Core.altitude(),uncorrected=Core.altitude(),pending=[];
    return {imuAcceleration:()=>acceleration,step(dt,target,hold,disturbance=0,pressureOffset=0,baroOnline=true,pressureNoise=0,delay=0,imuOnline=true,verticalInput,startupBias){
      const capture=time,now=Math.round(capture*1000);
      time+=dt;
      target=clamp(target,0,altitudeCeiling);
      if(!baroOnline){pa=null;pressureDelay=0;pending.length=0;}
      if(time>=nextSample){
        nextSample+=baroPeriod*(1+Math.floor((time-nextSample)/baroPeriod));
        if(baroOnline){
          noiseSeed=(Math.imul(noiseSeed,1664525)+1013904223)>>>0;
          const noise=(noiseSeed/4294967296-.5)*Math.sqrt(12)*pressureNoise;
          pending.push({capture,arrival:capture+delay,pressure:pressureAt(truth,capture)+pressureOffset+noise});
        }
      }
      let newPressure=false;
      for(let i=0;i<pending.length;){
        if(pending[i].arrival>capture+1e-9){i++;continue;}
        const [sample]=pending.splice(i,1);
        if(sample.capture<=lastCapture)continue;
        lastCapture=sample.capture;pa=sample.pressure;newPressure=true;
        stamp=Math.round(sample.capture*1000);arrivalStamp=now;pressureDelay=now-stamp;
      }
      const acc=imuOnline?(verticalInput??Core.levelVerticalInput(1+acceleration/gravity)):NaN;
      if(initialBias===undefined&&Number.isFinite(acc))initialBias=startupBias??acc;
      const z=observer.step(acc,dt,now,pa??0,stamp,target,hold,initialBias??0);
      const baseline=uncorrected.step(acc,dt,now,pa??0,arrivalStamp,target,false,initialBias??0);
      const baroRejected=Boolean(z.flags&8),baroAge=z.flags&1?z.age:Infinity;
      if(newPressure){
        if(baroRejected)rejectedSamples++;
        baroHeight=relativeHeight(pa,z.reference||101325)??baroHeight;
      }
      thrust+=dt/(.12+dt)*(z.command-thrust);
      const oldVelocity=velocity;
      velocity=clamp(velocity+(thrust+disturbance-.45*velocity)*dt,-8,8);
      const measuredTruth=truth;
      truth=clamp(truth+velocity*dt,0,altitudeCeiling);
      if((truth===0&&velocity<0)||(truth===altitudeCeiling&&velocity>0))velocity=0;
      acceleration=clamp((velocity-oldVelocity)/dt+.095+.045*Math.sin(.32*time)+.18*Math.sin(33*time)+.07*Math.sin(69*time),-36,28);
      return {target,truth:measuredTruth,estimate:z.height,velocity:oldVelocity,estimatedRate:z.rate,pa,hold,holdActive:z.active,
        disturbance,baroRejected,rejectedSamples,baroHeight,baroAge,bias:z.bias,sigma:z.sigma,pressureSigma:z.pressureSigma,
        valid:Boolean(z.flags&2),pressureDelay,imuCoasting:Boolean(z.flags&16),imuSuspended:Boolean(z.flags&32),imuBridges:z.imuBridges,
        uncorrectedHeight:baseline.flags&2?baseline.height:null};
    }};
  }
  const API={rad,clamp,wrap,gains,pidPolicy:Core.pidPolicy,state,mix,allocate,pwmQuantize,pid,pidFeedback,fuse,levelAttitude,attitudeRates,accelFit,createSim,pwmFramePeriod,simAccelCal,magCompareTarget,telemetry,sppFrameDecoder,sensorFrame,fusionFrame,controlFrame,gravityFrame,altitudeFrame,heading,receiverReplay,receiverReplayInput,
    relativeHeight,pressureForHeight,demoSensors,demoMagCal,calibratedMag,magFit,demoMagSamples,createAltitude,createVerticalObserver,altitudeCeiling,baroBridgeLimit};
  if(typeof module==='object')module.exports=API;else host.BenchMath=API;
})(globalThis);
