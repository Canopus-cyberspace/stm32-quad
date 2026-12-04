(function(host){
 'use strict';
 const common=typeof module==='object',worker=typeof importScripts==='function';
 if(worker)importScripts('core-binary.js','c-core.js','math.js');
 const M=common?require('./math.js'):host.BenchMath;
 const limits=[.15,.1,.06],names=['ROLL','PITCH','YAW'];
 const weights={balanced:[1,.7,.55,.65,.2],fast:[.95,.36,1.25,.5,.18],gentle:[.85,1.65,.45,.8,.32]};
 const dt=.005;

 function cases(a,validation){
  if(validation)return [
   {name:'反向滚转 / 阵风',target:[-.85*a,0,0],wind:19,noise:3,reverse:4.25,base:.56},
   {name:'三轴 / 高输出余量',target:[-.7*a,.75*a,-a],base:.68,noise:2,reverse:4.25},
   {name:'偏航反转 / 磁场与 IMU 中断',target:[0,0,-1.25*a],noise:2,mag:true,gap:true,reverse:4.25},
  ];
  return [
   {name:'滚转阶跃',target:[a,0,0]},
   {name:'俯仰反转',target:[0,-a,0],reverse:4.25},
   {name:'偏航阶跃',target:[0,0,1.25*a]},
   {name:'三轴 / 低输出饱和',target:[a,-.8*a,a],base:.20,reverse:4.25},
   {name:'风载 / 噪声',target:[-.65*a,.85*a,.4*a],wind:31,noise:4,load:6},
   {name:'磁场干扰 / IMU 中断',target:[.55*a,0,a],mag:true,gap:true},
  ];
 }

 function runCase(c,p,a,seed,objective){
  const sim=M.createSim(false,M.pwmFramePeriod,{policy:p.policy,seed});
  let count=0,square=0,tail=0,tailCount=0,saturation=0,overshoot=0,lastBad=0,settling=0,transition=.8;
  let fault='',sawDrop=false,previous=[0,0,0],start=[0,0,0],reversed=false;
  for(let i=1;i<=1600;i++){
   const t=i*dt,reverse=t>=(c.reverse??Infinity);
   if(reverse&&!reversed){settling+=lastBad-transition;transition=lastBad=c.reverse;start=c.target;reversed=true;}
   const goal=t<.8?previous:reverse?c.target.map(x=>-.8*x):c.target;
   const online=!c.gap||t<2.2||t>=2.39;
   const f=sim.step(dt,goal,p.gains,c.noise??.75,c.wind??0,true,M.simAccelCal,M.demoMagCal,
     c.mag&&t>=1.5&&t<2.7,c.base??.45,0,c.load??0,0,online);
   if(f.truth.some((v,j)=>!Number.isFinite(v)||(j<2&&Math.abs(v)>=74))||
      f.control.pwmCommand.some(v=>!Number.isInteger(v)||v<1000||v>1200)){fault='姿态或 PWM 超限';break;}
   if(!(f.imuStatus&1)){
    if(c.gap&&t>=2.2)sawDrop=true;
    if(f.control.requested.some(v=>v!==0)){fault='IMU 不可用时产生控制请求';break;}
    if(t>=(c.gap?4.5:.2)){fault='姿态未恢复';break;}
   }
   if(t<.8)continue;
   count++;
   const error=goal.map((v,j)=>M.wrap(f.truth[j]-v));
   const squared=error.reduce((sum,e)=>sum+e*e,0);
   square+=squared;
   if(t>=7){tail+=squared;tailCount++;}
   if(error.some((e,j)=>Math.abs(e)>Math.max(2,.12*Math.abs(goal[j]))))lastBad=t;
   error.forEach((e,j)=>{
    const direction=Math.sign(goal[j]-start[j]);
    if(direction)overshoot=Math.max(overshoot,direction*e);
   });
   if(f.control.pwmCommand.some(v=>v===1000||v===1200))saturation++;
  }
  if(c.gap&&!sawDrop)fault||='IMU 中断未被检出';
  const rms=Math.sqrt(square/(3*Math.max(1,count))),residual=Math.sqrt(tail/(3*Math.max(1,tailCount)));
  const fraction=saturation/Math.max(1,count),settle=(settling+lastBad-transition)/(c.reverse?2:1);
  const metrics=[rms/a,overshoot/a,settle/4,residual/a,fraction];
  const score=metrics.reduce((sum,x,i)=>sum+x*weights[objective][i],0);
  return {name:c.name,rms,residual,overshoot,settle,fraction,score,fault};
 }

 function assess(suite,profile,angle,objective,seed){
  const cases=suite.map((c,i)=>runCase(c,profile,angle,seed+i*79,objective));
  const scores=cases.map(c=>c.score);
  const score=scores.reduce((sum,x)=>sum+x,0)/scores.length+.24*Math.max(...scores);
  return {cases,score,pass:cases.every(c=>!c.fault)};
 }

 function validateSettings(gains,policy,angle,objective){
  if(gains.length!==3||gains.some(row=>row.length!==3||row.some((v,j)=>!Number.isFinite(v)||v<0||v>limits[j]))||
     policy.length!==4||policy.some((v,j)=>!Number.isFinite(v)||v<[.005,.04,0,1][j]||v>[.12,.5,1,15][j])||
     !Number.isFinite(angle)||angle<5||angle>35||!Object.hasOwn(weights,objective))throw new RangeError('调参范围无效');
 }

 async function tune({gains,policy=M.pidPolicy,angle=20,objective='balanced',onProgress=()=>{},cancelled=()=>false}){
  validateSettings(gains,policy,angle,objective);
  const training=cases(angle,false),validation=cases(angle,true),base={gains,policy};
  const reference=assess(training,base,angle,objective,19023),holdout=assess(validation,base,angle,objective,76541);
  let best={profile:base,...reference},tested=0,seed=0xab1507;
  const finalists=[],seen=new Set([JSON.stringify(base)]),total=48;
  const random=()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
  const quantize=(value,max)=>Math.round(M.clamp(value,0,max)*10000)/10000;
  const variants=[[.02,.085,.08,4],[.05,.3,.24,7],[.028,.105,.08,3],[.065,.15,.32,9],[.015,.22,.2,6],[.04,.075,.03,10]];
  const candidates=[[1.3,1.4,1.6],[1.4,1,2],[1.12,.7,1.55],[.85,1.7,1.3],[1.6,1.7,2.6],[1.7,1.15,2.2]];
  for(let n=0;n<total;n++){
   if(cancelled())return null;
   const from=n<12?(n<6?base:{gains:M.gains,policy}):best.profile;
   const axis=n<12?-1:Math.floor(random()*4)-1;
   const profile={gains:from.gains.map((row,i)=>row.map((v,j)=>{
     if(axis>=0&&i!==axis)return v;
     const factor=n<12?candidates[n%6][j]:1+(random()-.46)*(n<32?.85:.45);
     return quantize((v||M.gains[i][j]*.2)*factor,limits[j]);
    })),policy:n<12?variants[n%6]:n%3===0?variants[Math.floor(random()*variants.length)]:from.policy};
   const key=JSON.stringify(profile);
   if(!seen.has(key)){
    seen.add(key);tested++;
    const result={profile,...assess(training,profile,angle,objective,19023)};
    if(result.pass){
     finalists.push(result);
     finalists.sort((a,b)=>a.score-b.score);
     if(!best.pass||result.score<best.score)best=result;
    }
   }
   onProgress(n+1,total);
   await new Promise(resolve=>setTimeout(resolve,0));
  }
  let winner=null;
  for(const candidate of finalists){
   if(cancelled())return null;
   const within=(result,baseline)=>result.cases.every((c,i)=>c.score<=1.10*baseline.cases[i].score+.025);
   if(candidate.score>.985*reference.score||!within(candidate,reference))continue;
   const checked=assess(validation,candidate.profile,angle,objective,76541);
   if(checked.pass&&checked.score<=.985*holdout.score&&within(checked,holdout)){
    winner={...candidate,validation:checked};
    break;
   }
   await new Promise(resolve=>setTimeout(resolve,0));
  }
  return {reference,holdout,winner,tested};
 }

 function header(profile){
  validateSettings(profile.gains,profile.policy,20,'balanced');
  const f=x=>`${x.toFixed(6)}f`;
  const [derivative_tau,unwind_tau,integral_floor,integral_band]=profile.policy;
  return ['#pragma once','',...profile.gains.map(([kp,ki,kd],i)=>
    `#define BENCH_PID_${names[i]} { .kp=${f(kp)}, .ki=${f(ki)}, .kd=${f(kd)} }`),
    `#define BENCH_PID_POLICY { .derivative_tau=${f(derivative_tau)}, .unwind_tau=${f(unwind_tau)}, .integral_floor=${f(integral_floor)}, .integral_band=${f(integral_band)} }`,''].join('\n');
 }

 const api={tune,header};
 if(common)module.exports=api;
 else if(worker)host.onmessage=async({data})=>{
  try{
   const result=await tune({...data,onProgress:(done,total)=>postMessage({type:'progress',done,total})});
   postMessage({type:'result',result});
  }catch(e){postMessage({type:'error',error:e.message});}
 };
 else host.BenchPidTuner=api;
})(globalThis);
