(()=>{'use strict';
const $=s=>document.getElementById(s), M=BenchMath, T=BenchPidTuner, axes=['Roll','Pitch','Yaw'], axesZh=['滚转','俯仰','偏航'];
const palette=['#87efd4','#ffd396','#a2b5ff','#f5a1d1'];
const attitudeReady=f=>Boolean(f&&(f.live?(f.status&81)===17:f.imuStatus&1));
const radioLinks=['ble','spp'],sppService='00001101-0000-1000-8000-00805f9b34fb';
const linkName={usb:'USB 串口',ble:'蓝牙 BLE',spp:'经典蓝牙 SPP'};
const api={sim:M.createSim(),history:[],logs:[],paused:false,latest:null,fit:null,fitActive:null,t:0,port:null,reader:null,writer:null,rxTime:0,stream:false,path:null,connecting:false,sppBinary:null,
 pane:'Overview',aux:null,auxRx:0,pressureBase:null,pressureModel:0,fusion:null,control:null,gravity:null,liveAltitude:null,boardDiagnostics:null,magSamples:[],magFit:null,magCapture:false,
 liveMagCal:null,magSent:null,simMagCal:M.demoMagCal,magStart:0,magUntil:0,magFault:null,stillDemoUntil:0,magCompareStart:null,
 pwmTrial:null,pwmHistory:[],receiverTrace:null,pidPolicy:M.pidPolicy,escStopRequestedAt:null,
 vertical:M.createAltitude(),heightZero:0,heightStep:null,gustUntil:0,spikeUntil:0,accelUntil:0,baroOutageUntil:0,baroNoiseUntil:0,baroDelayUntil:0,imuGapUntil:0};
const panes=['Overview','Tune','Sensor','Cal'];
function openPanel(name){
 api.pane=name;
 for(const p of panes){$('view'+p).setAttribute('aria-pressed',String(p===name));$('panel'+p).hidden=p!==name;}
 if(name==='Cal')drawMagCalibration();
}
addEventListener('resize',()=>{if(api.pane==='Cal')drawMagCalibration();});
panes.forEach((p,i)=>{
 const button=$('view'+p);button.onclick=()=>openPanel(p);
 button.onkeydown=e=>{
  const offset={ArrowLeft:-1,ArrowUp:-1,ArrowRight:1,ArrowDown:1}[e.key];
  if(!offset)return;e.preventDefault();const next=panes[(i+offset+panes.length)%panes.length];openPanel(next);$('view'+next).focus();
 };
});
const say=(s,error=false)=>{$('message').textContent=s;$('message').dataset.error=error;};
const gainReadouts=[];
const input=Array.from({length:3},(_,i)=>{
 const tr=document.createElement('tr'),th=document.createElement('th');th.textContent=axes[i];tr.append(th);
 const row=[];gainReadouts.push(row);
 const cells=M.gains[i].map((v,j)=>{
  const td=document.createElement('td'),el=document.createElement('input'),out=document.createElement('output');
  el.type='range';el.min=0;el.max=[.15,.1,.06][j];el.step=.0001;el.value=v;
  el.setAttribute('aria-label',axesZh[i]+[' Kp',' Ki',' Kd'][j]);
  out.textContent=v.toFixed(4);out.setAttribute('aria-hidden','true');
  row.push(out);td.append(el,out);tr.append(td);return el;
 });$('gains').append(tr);return cells;
});
const selectedGains=()=>input.map((r,i)=>r.map((el,j)=>el.value.trim()===''?M.gains[i][j]:M.clamp(Number(el.value)||0,0,Number(el.max))));
function setGainValues(gains){
 input.forEach((row,i)=>row.forEach((el,j)=>{el.value=gains[i][j];gainReadouts[i][j].textContent=gains[i][j].toFixed(4);}));
}
const pid={active:null,reply:null,blocked:false,timer:null,dirty:new Set()};
const tuner={run:null,winner:null};
function simWithPolicy(){return M.createSim(false,M.pwmFramePeriod,{policy:api.pidPolicy});}
const samplesByChannel=['横滚','俯仰','油门','偏航'].map((axis,i)=>{
 const item=document.createElement('div'), label=document.createElement('small');
 const value=document.createElement('output'), meter=document.createElement('meter');
 label.textContent=`CH${i+1} · ${axis}`;
 meter.setAttribute('aria-label',label.textContent);meter.hidden=true;
 item.append(label,value,meter);$('sampleChannels').append(item);
 return {label,value,meter};
});
function pidFeedback(text,kind=''){
 const el=$('pidFeedback');el.textContent=text;el.dataset.kind=kind;
}
function stopAutoGains(){
 clearTimeout(pid.timer);pid.timer=null;pid.dirty.clear();
 $('autoGains').checked=false;
}
function resetPidSession(text){
 stopAutoGains();
 pid.active=null;pid.blocked=false;
 pid.reply?.finish(new Error(text));
 pidFeedback(text);
}
const makeMetric=(item)=>{const d=document.createElement('div');const k=document.createElement('span'),v=document.createElement('b');k.textContent=item;d.append(k,v);$('metrics').append(d);return v;};
const metrics=axesZh.map((item,i)=>makeMetric(item+' / '+axes[i]));
const labels=['+X','−X','+Y','−Y','+Z','−Z'],samples=Array(6).fill(null);
const faces=labels.map((s,i)=>{const b=document.createElement('button');b.textContent=s;b.setAttribute('aria-pressed','false');b.onclick=()=>capture(i);$('faces').append(b);return b;});
function setSamples(list){list.forEach((v,i)=>{samples[i]=v;faces[i].setAttribute('aria-pressed',Boolean(v));});api.fit=null;api.fitActive=null;refreshControls();}
function capture(i){
 const data=api.history.filter(v=>v.live&&(v.status&1)).slice(-18);
 if(!api.port||!api.stream||performance.now()-api.rxTime>350||data.length<18){say('请先连接实物并收集至少 18 帧；也可加载演示样本。',true);return;}
 const a=[0,1,2].map(j=>data.reduce((s,v)=>s+v.raw[j],0)/data.length),axis=Math.floor(i/2),sign=i%2?-1:1;
 if(a[axis]*sign<.77||Math.max(...a.filter((_,j)=>j!==axis).map(Math.abs))>.38||
   data.some(v=>Math.hypot(...v.raw.map((x,j)=>x-a[j]))>.045||Math.hypot(...v.gyro)>5)){
  say('请让该轴按标记朝上，并保持静止。',true);return;
 }
 samples[i]=a;faces[i].setAttribute('aria-pressed','true');api.fit=null;api.fitActive=null;refreshControls();say('已采集 '+labels[i]+'：'+a.map(x=>x.toFixed(3)).join(', ')+' g');
}
$('demo').onclick=()=>{
 if(api.port){say('实物连接时请采集传感器样本；断开串口可使用演示。',true);return;}
 const b=[.075,-.041,.09],k=[.94,1.07,.97];setSamples(labels.map((_,i)=>b.map((v,j)=>v+(Math.floor(i/2)===j?(i%2?-1:1)/k[j]:0))));
 $('calReport').textContent='已填入带偏置和比例误差的仿真样本。';say('演示样本就绪');
};
$('fit').onclick=()=>{
 if(samples.some(v=>!v)){say('请采满六面或加载演示样本。',true);return;}
 try{api.fit=M.accelFit(samples);if(!api.port)api.fitActive=api.fit.params.slice();
 const p=api.fit.params,fmt=x=>x.toFixed(5);
 $('calReport').textContent='偏置 [g]  '+p.slice(0,3).map(fmt).join(' / ')+'\n比例      '+p.slice(3).map(fmt).join(' / ')+'\nRMS²范数残差  '+api.fit.rms.toExponential(3)+'\n残差迭代  '+api.fit.trace.map(x=>x.toExponential(1)).join(' → ');
 refreshControls();say(api.port?'拟合完成，可写入实物 RAM。':'拟合完成，校准已应用到仿真。');
 }catch(e){say(e.message,true);}
};
function refreshControls(){
 const ready=Boolean(api.port&&api.stream),wireless=radioLinks.includes(api.path),bench=$('enable').checked||Boolean((api.latest?.status||0)&4);
 const quadcopter2=Boolean(api.latest?.status&128);
 const escStop=(api.latest?.status&136)===136;
 const mayWrite=ready&&!api.sppBinary&&(!wireless||Boolean(api.latest?.status&32));
 for(const [id,path] of [['serial','usb'],['ble','ble'],['spp','spp']]){
  $(id).textContent=api.path===path?`断开 ${linkName[path]}`:path==='spp'?'经典蓝牙':`连接 ${path.toUpperCase()}`;
  $(id).disabled=api.connecting||Boolean(api.path&&api.path!==path);
 }
 $('source').textContent=api.sppBinary?'● SPP · 二进制只读':
  api.port?(ready?`● LIVE · ${linkName[api.path]}`:`◌ ${linkName[api.path]} · 等待遥测`):'● SIM · C/WebAssembly';
 $('receiverReplay').disabled=$('receiverTrace').disabled=Boolean(api.port);
 if(api.port&&$('trace').value==='rcReplay')$('trace').value='pwm';
 const canTune=mayWrite&&!bench&&!pid.blocked;
 $('enable').disabled=!ready||wireless||(quadcopter2&&!escStop)||Boolean(pid.active);
 $('enableText').textContent=escStop?'通过 USB 允许固定停机脉冲':'通过 USB 请求 PWM';
 $('sendGains').disabled=!canTune||Boolean(pid.active);
 $('autoGains').disabled=!canTune;
 if(!canTune)stopAutoGains();
 $('sendCal').disabled=!mayWrite||bench||!api.fit||Boolean(pid.active);
 $('bleStop').disabled=!wireless||!mayWrite||quadcopter2;
 $('liveTune').hidden=!api.port;$('simTune').hidden=Boolean(api.port);
 $('applyTuner').disabled=Boolean(api.port)||!tuner.winner;
 $('pidHelp').textContent=escStop?'参数写入固件 RAM。请先撤销停机脉冲请求再写入。':quadcopter2?
  '参数写入固件 RAM，重启后恢复默认。电调输出锁定，可在连接经典蓝牙时发送。':
  '仿真参数随编辑立即变化。实物写入保存在 RAM，需要关闭 PWM，蓝牙写入需 JP8 授权。';
 $('hwHelp').textContent=escStop?'拆桨验证。CH3 在最低位才输出固定脉宽，推高油门或接收机脉冲中断后须重新请求。':quadcopter2?
  'Quadcopter_2 台架版可读取四路遥控脉宽，并通过经典蓝牙调节 RAM 参数。电调输出已锁定。':
  '启动需要 USB 和实体联锁。蓝牙默认只读，短接 JP8 后可写参数或关闭 PWM。';
 if(bench&&api.magCapture){api.magCapture=false;$('magCapture').textContent='重新采集';say('PWM 请求已开启，磁场采集已结束。');}
 $('pause').disabled=$('reset').disabled=Boolean(api.port);
 for(const id of ['simAlt','altHold','altDisturb','altPressure','altOutage','altNoise','altDelay','imuGapDuration','imuGap','magFault','magDisturb','magDelay','magDemo','simCollective','mixDemo','dDemo','quantDemo','pwmDemo','accelShock'])$(id).disabled=Boolean(api.port);
 $('altStep').disabled=Boolean(api.port)||Number($('simAlt').max)<5;
 $('magCapture').disabled=!ready||bench;
 $('magFit').disabled=api.magCapture||api.magSamples.length<40;
 $('magSend').disabled=!mayWrite||bench||!api.magFit||!api.fusion||Boolean(pid.active);
 $('magDisable').disabled=!mayWrite||bench||!(api.fusion?.flags&1)||Boolean(pid.active);
}
async function write(s){
 if(!api.writer)throw new Error('设备链路未打开');
 if(api.sppBinary)throw new Error('当前经典蓝牙遥测为只读');
 await api.writer.write(new TextEncoder().encode(s+'\n'));
}
$('enable').onchange=async()=>{
 api.escStopRequestedAt=$('enable').checked&&(api.latest?.status&136)===136?performance.now():null;
 try{await write($('enable').checked?'B,1':'B,0');refreshControls();}
 catch(e){$('enable').checked=false;refreshControls();say(e.message,true);}
};
function sendAxis(axis,gains){
 return new Promise((resolve,reject)=>{
  const timeout=setTimeout(()=>{
   pid.blocked=true;
   finish(new Error('回执超时，当前轴状态待确认。重新连接后可再次写入。'));
  },2500);
  function finish(error){
   clearTimeout(timeout);pid.reply=null;
   if(error)reject(error);else resolve();
  }
  const reply={finish};
  pid.reply=reply;
  write(`P,${axis},${gains.join(',')}`).catch(error=>{
   if(pid.reply!==reply)return;
   pid.blocked=true;finish(error);
  });
 });
}
async function sendPid(axesToSend){
 if($('sendGains').disabled||!axesToSend.length)return;
 const commands=axesToSend.map(axis=>[axis,input[axis].map(el=>el.value.trim()===''?NaN:Number(el.value))]);
 const invalid=commands.find(([axis,gains])=>gains.some((gain,j)=>!Number.isFinite(gain)||gain<0||gain>Number(input[axis][j].max)));
 if(invalid){pidFeedback(`${axesZh[invalid[0]]}增益超出范围或尚未填全。`,'warn');return;}
 const request={};
 const acknowledged=[];
 pid.active=request;refreshControls();
 try{
  for(const [axis,gains] of commands){
   if(!api.stream||$('autoGains').disabled)throw new Error('调参不可用，等待实物遥测和写权限。');
   pidFeedback(`等待${axesZh[axis]}回执 · 已收到 ${acknowledged.length}/${commands.length}`);
   await sendAxis(axis,gains);
   if(pid.active!==request)return;
   acknowledged.push(axesZh[axis]);
  }
  pidFeedback(`固件已接收${acknowledged.join('、')}参数`,'ok');
 }catch(error){
  if(pid.active!==request)return;
  stopAutoGains();
  const received=acknowledged.length?`已收到${acknowledged.join('、')}回执。 `:'';
  pidFeedback(received+error.message,'warn');
 }finally{
  if(pid.active===request){pid.active=null;refreshControls();schedulePid();}
 }
}
function schedulePid(){
 clearTimeout(pid.timer);pid.timer=null;
 if(!$('autoGains').checked||pid.active||!pid.dirty.size)return;
 pid.timer=setTimeout(()=>{
  const pending=[...pid.dirty].sort();
  pid.dirty.clear();sendPid(pending);
 },350);
}
input.forEach((row,axis)=>row.forEach((el,j)=>{
 el.oninput=()=>{
  gainReadouts[axis][j].textContent=Number(el.value).toFixed(4);
  if(!$('autoGains').checked)return;
  pid.dirty.add(axis);schedulePid();
 };
}));
$('autoGains').onchange=()=>{
 if(!$('autoGains').checked)stopAutoGains();
 else pidFeedback('编辑增益后自动发送，逐轴等待固件回执。');
};
$('sendGains').onclick=()=>{pid.dirty.clear();schedulePid();return sendPid([0,1,2]);};
$('sendCal').onclick=async()=>{
 try{await write('C,'+api.fit.params.map(x=>x.toFixed(7)).join(','));}
 catch(e){say(e.message,true);}
};
$('bleStop').onclick=async()=>{try{await write('B,0');}catch(e){say(e.message,true);}};
function clearCompassSamples(){
 api.magSamples=[];api.magFit=null;api.magCapture=false;
 $('magPlot').hidden=true;
 $('magCapture').textContent='开始采集';$('magCount').textContent='0 组样本';
 $('magReport').textContent='等待采集。写入实物的参数保存在 RAM，重启后须重新写入。';
}
$('magCapture').onclick=()=>{
 if(api.magCapture){api.magCapture=false;$('magCapture').textContent='重新采集';}
 else{
  if(!currentSensor()?.mag){say('请等到 J4 磁罗盘开始输出数据。',true);return;}
  clearCompassSamples();api.magCapture=true;$('magCapture').textContent='停止采集';
  $('magReport').textContent='正在记录转动时的三轴磁场。各轴和斜向都转到后，停止采集并求解。';
 }
 refreshControls();
};
$('magDemo').onclick=()=>{
 clearCompassSamples();api.magSamples=M.demoMagSamples(true);$('magCount').textContent=api.magSamples.length+' 组样本';
 $('magReport').textContent='演示样本包含交叉轴畸变和少量磁干扰，可求解校准并应用到仿真。';refreshControls();
};
$('magFit').onclick=()=>{
 try{
  api.magFit=M.magFit(api.magSamples);
  const {params,coverage,rms,rawRms,used}=api.magFit;
  const format=(values,digits)=>values.map(v=>v.toFixed(digits)).join(' / ');
  $('magReport').textContent='XYZ 偏置   '+format(params.slice(0,3),2)+' µT\nXYZ 主对角 '+format(params.slice(3,6),3)+
   '\nXY / XZ / YZ '+format(params.slice(7),3)+'\n参考磁场   '+params[6].toFixed(1)+' µT\n方向覆盖   '+coverage+' / 8   ·   有效 '+used+' / '+api.magSamples.length+
   '\n磁场模长 RMS 偏差   '+(100*rawRms).toFixed(2)+'% → '+(100*rms).toFixed(2)+'%';
  if(!api.port){api.simMagCal=params;say('罗盘校准已应用到仿真。');}
  else say('校准求解完成，可写入实物。');
 }catch(e){api.magFit=null;$('magReport').textContent=e.message;say(e.message,true);}
 drawMagCalibration();
 refreshControls();
};
$('magSend').onclick=async()=>{
 const sent=api.magFit.params.map(x=>Number(x.toFixed(5)));
 api.magSent=sent;
 try{await write('M,'+sent.join(','));}catch(e){if(api.magSent===sent)api.magSent=null;say(e.message,true);}
};
$('magDisable').onclick=async()=>{try{await write('M,0');}catch(e){say(e.message,true);}};
function push(frame){
 frame.zeroPa=api.pressureBase;
 api.latest=frame;api.history.push(frame);api.logs.push(frame);
 while(api.history.length>450||api.history.length>1&&frame.t-api.history[0].t>13)api.history.shift();
 if(api.logs.length>16000)api.logs.splice(0,1000);
}
function noteSensor(a){
 api.aux=a;api.auxRx=performance.now();
 if(a.pa!==null&&(api.pressureBase===null||api.pressureModel!==a.model)){api.pressureBase=api.port?a.pa:101325;api.pressureModel=a.model;}
 if(api.latest&&Math.abs(api.latest.t-a.t)<.06){api.latest.aux=a;api.latest.zeroPa=api.pressureBase;}
 if(api.magCapture&&a.mag&&a.mag.some((v,i)=>v!==api.magSamples.at(-1)?.[i])){
  api.magSamples.push(a.mag);$('magCount').textContent=api.magSamples.length+' 组样本';
  if(api.magSamples.length===900)$('magCapture').onclick();
 }
}
function reset(logs=false){
 api.escStopRequestedAt=null;
 api.history=[];api.latest=null;api.t=0;api.aux=null;api.auxRx=0;api.pressureBase=null;api.pressureModel=0;
 api.fusion=null;api.control=null;api.gravity=null;api.liveAltitude=null;api.boardDiagnostics=null;api.liveMagCal=null;api.magSent=null;api.vertical=M.createAltitude();api.heightZero=0;
 api.gustUntil=api.magStart=api.magUntil=api.stillDemoUntil=api.spikeUntil=api.accelUntil=api.baroOutageUntil=api.baroNoiseUntil=api.baroDelayUntil=api.imuGapUntil=0;
 syncHeightRange();
 if(logs)api.logs=[];api.sim=simWithPolicy();api.magCompareStart=null;api.pwmTrial=null;api.pwmHistory=[];
}
async function detach(reason){
 const p=api.port,r=api.reader,w=api.writer;
 if(!p)return;const path=api.path;api.port=null;api.reader=null;api.writer=null;api.stream=false;api.path=null;api.sppBinary=null;$('enable').checked=false;
 resetPidSession('等待实物连接');
 if(w){if(path==='usb'){try{await w.write(new TextEncoder().encode('B,0\n'));}catch{}}try{w.releaseLock();}catch{}}
 if(r){try{await r.cancel();}catch{} try{r.releaseLock();}catch{}}
 try{await p.close();}catch{}
 reset();clearCompassSamples();api.paused=false;setSamples(Array(6).fill(null));refreshControls();say(reason||'已断开设备，切回仿真。');
}
function accept(line){
 if(/^D,(?:\d+,){9}\d+(?:,\d+,\d+,[12])?$/.test(line)){
  const [,scl,sda,imu,address,error,e1,e2,e3,e4,high,period,captureMode]=line.slice(2).split(',').map(Number);
  api.boardDiagnostics={scl,sda,imu,address,error,edges:[e1,e2,e3,e4],high,period,captureMode};
  return;
 }
 const f=M.telemetry(line);
 if(f){
  const old=api.latest?.status;
  if(api.latest?.live&&f.t<api.latest.t&&api.latest.t-f.t>.05){
   reset();api.stream=false;clearCompassSamples();resetPidSession('固件已重启，PID 参数恢复默认。');
  }
  api.rxTime=performance.now();push({...f,live:true,path:api.path,magCal:api.liveMagCal,aux:api.aux&&Math.abs(api.aux.t-f.t)<.38?api.aux:null});
  if(!(f.status&4))api.control=null;
  if((f.status&136)===136&&$('enable').checked){
   if(f.status&4)api.escStopRequestedAt=null;
   else if(api.escStopRequestedAt===null||performance.now()-api.escStopRequestedAt>650){
    $('enable').checked=false;api.escStopRequestedAt=null;
    write('B,0').catch(()=>{});refreshControls();say('固定停机脉冲已撤销。请确认 CH3 在最低位后重新请求。');
   }
  }
  if((f.status&81)!==17){api.gravity=null;api.fusion=null;}
  if(!api.stream||old!==f.status){api.stream=true;refreshControls();}return;
 }
 const sensor=M.sensorFrame(line);if(sensor){noteSensor(sensor);return;}
 const control=M.controlFrame(line);
 if(control&&api.latest?.live&&(api.latest.status&4)&&api.latest.t===control.t){api.latest.control=api.control=control;return;}
 const gravity=M.gravityFrame(line);
 if(gravity&&api.latest?.live&&attitudeReady(api.latest)&&api.latest.t===gravity.t){api.latest.gravity=api.gravity=gravity;return;}
 const altitude=M.altitudeFrame(line);
 if(altitude&&api.latest?.live&&api.latest.t===altitude.t){api.latest.altitude=api.liveAltitude=altitude;return;}
 const fusion=M.fusionFrame(line);
 if(fusion&&api.latest?.live&&attitudeReady(api.latest)&&Math.abs(api.latest.t-fusion.t)<.026){
  const prev=api.fusion?.flags;api.latest.fusion=api.fusion=fusion;
  if(prev!==fusion.flags)refreshControls();return;
 }
 const ack=line.trim();
 if(pid.reply){
  if(ack==='A,PID'){pid.reply.finish();return;}
  if(ack==='E,BLE_WRITE_GATED'||ack==='E,COMMAND_OR_INTERLOCK'){
   pid.reply.finish(new Error(ack==='E,BLE_WRITE_GATED'?'固件拒绝无线写入。':'固件拒绝此轴参数或当前联锁禁止写入。'));
   return;
  }
 }
 if(ack==='A,MAG'){if(api.magSent)api.liveMagCal=api.magSent;api.magSent=null;say('罗盘校准已排队，应用状态见「飞行总览」。');}
 else if(ack==='A,MAG_OFF'){api.liveMagCal=null;say('停用磁修正请求已排队。');}
 else if(line.startsWith('A,'))say('固件已接收：'+(line.includes('PWM_OFF')?'关闭 PWM 请求':line.includes('PID')?'PID 参数':'加速度校准'));
 if(ack==='E,MAG_RANGE'){
  api.magSent=null;say('固件拒绝罗盘参数。请使用 A4.4 或更新的随包固件并重新求解。',true);
 }else if(line.startsWith('E,'))say(ack==='E,BLE_WRITE_GATED'?'蓝牙未获写权限，请检查实体 JP8。':'固件拒绝请求：'+line.slice(2).trim(),true);
}
let heartbeat=false,lastProbe=0;
async function connect(path){
 if(api.port){await detach();return;}
 if(api.connecting)return;
 const wireless=radioLinks.includes(path),gatt=path==='ble';
 if(!(gatt?navigator.bluetooth:navigator.serial)){say('请用支持 '+(gatt?'Web Bluetooth':'Web Serial')+' 的 Chrome 或 Edge，访问 http://localhost:8765。',true);return;}
 let p;
 api.connecting=true;refreshControls();
 try{if(gatt)p=await BenchBLE.open(navigator.bluetooth);
 else{
  p=await navigator.serial.requestPort(path==='spp'?{filters:[{bluetoothServiceClassId:sppService}]}:undefined);
  const service=p.getInfo?.().bluetoothServiceClassId;
  if(path==='usb'&&service)throw new Error('此设备是蓝牙串口，请使用「经典蓝牙」。');
  if(path==='spp'&&String(service).toLowerCase()!==sppService&&service!==0x1101)
   throw new Error('请选择已配对的 SPP 蓝牙串口。');
  await p.open({baudRate:115200,dataBits:8,stopBits:1,parity:'none'});
 }
 const r=p.readable.getReader(),w=p.writable.getWriter();api.port=p;api.reader=r;api.writer=w;
 api.path=path;api.connecting=false;api.stream=false;lastProbe=performance.now();clearCompassSamples();setSamples(Array(6).fill(null));reset();refreshControls();
 resetPidSession('连接后可编辑并写入 PID。');
 if(path!=='spp')await write(wireless?'\nQ':'B,0');
 const binary=path==='spp'?M.sppFrameDecoder():null;
 let cache='';const d=new TextDecoder();
 while(api.port===p){
  const {value,done}=await r.read();
  if(done||api.port!==p)break;
  const frames=binary?.(value);
  if(frames?.length){
   const first=!api.sppBinary;
   api.sppBinary??={total:0,ids:new Set()};
   api.sppBinary.total+=frames.length;
   frames.forEach(frame=>api.sppBinary.ids.add(frame.id));
   api.rxTime=performance.now();api.stream=false;
   if(first){refreshControls();pidFeedback('当前固件只提供二进制遥测，PID 写入不可用。');say('已收到 AA FF 二进制遥测，当前会话为只读。');}
  }
  if(api.sppBinary)continue;
  cache+=d.decode(value,{stream:true});
  const lines=cache.split('\n');cache=lines.pop();
  if(cache.length>512)cache='';
  for(const l of lines)accept(l);
 }
 if(api.port===p)await detach('设备连接已结束。');
 }catch(e){if(api.port===p)await detach('设备已断开：'+e.message);else{try{await p?.close();}catch{}say('无法连接：'+e.message,true);}}
 finally{api.connecting=false;refreshControls();}
}
$('serial').onclick=()=>connect('usb');$('ble').onclick=()=>connect('ble');$('spp').onclick=()=>connect('spp');
setInterval(async()=>{
 if(!api.port||api.sppBinary)return;
 const now=performance.now(),wireless=radioLinks.includes(api.path);
 if(api.stream&&now-api.rxTime>(wireless?1800:700)){api.stream=false;$('enable').checked=false;refreshControls();if(!wireless)try{await write('B,0');}catch{}}
 if(wireless){if(now-lastProbe>=950&&!heartbeat){lastProbe=now;heartbeat=true;try{await write('Q');}catch{if(api.port)await detach('蓝牙连接已中断。');}finally{heartbeat=false;}}return;}
 if(api.stream&&$('enable').checked&&!heartbeat){heartbeat=true;try{await write('H');}catch{if(api.port)await detach('心跳发送失败，已断开串口。');}finally{heartbeat=false;}}
},150);
$('pause').onclick=()=>{api.paused=!api.paused;$('pause').textContent=api.paused?'继续仿真':'暂停仿真';};
$('reset').onclick=()=>{reset(true);api.paused=false;$('pause').textContent='暂停仿真';};
$('defaults').onclick=()=>{
 stopAutoGains();setGainValues(M.gains);
 if(api.pidPolicy!==M.pidPolicy){api.pidPolicy=M.pidPolicy;if(!api.port)reset();}
 say('默认参数已恢复到编辑区。');
};
$('tuneAngle').oninput=()=>{$('tuneAngleValue').textContent=$('tuneAngle').value+'°';};
function renderTuneReport(result){
 const {winner,holdout,reference,tested}=result,rows=$('tunerRows');rows.replaceChildren();
 for(const [base,better,label] of [[reference,winner,'搜索'],[holdout,winner?.validation,'验证']]){
  base.cases.forEach((c,i)=>{
   const tr=document.createElement('tr'),name=document.createElement('th'),best=better?.cases[i];
   name.setAttribute('scope','row');name.textContent=`${label} · ${c.name}${c.fault?' · '+c.fault:''}`;tr.append(name);
   for(const [key,scale] of [['rms',1],['overshoot',1],['settle',1],['fraction',100]]){
    const td=document.createElement('td'),format=v=>(v*scale).toFixed(2);
    td.textContent=format(c[key])+(best?' → '+format(best[key]):'');tr.append(td);
   }
   rows.append(tr);
  });
 }
 $('tunerReport').hidden=false;
 if(!winner){
  $('tunerPolicy').textContent='表格为当前参数的基线结果。';
  $('tunerStatus').textContent=`已测试 ${tested} 组候选。没有候选同时通过安全检查和两组评分门槛。`;
  return;
 }
 const [d,unwind,floor,band]=winner.profile.policy;
 const gainText=winner.profile.gains.map((g,i)=>`${axesZh[i]} ${g.map(x=>x.toFixed(4)).join(' / ')}`).join(' · ');
 $('tunerPolicy').textContent=`${gainText}。D 滤波 ${(1000*d).toFixed(0)} ms，抗饱和回算 ${(1000*unwind).toFixed(0)} ms，积分权重下限 ${(floor*100).toFixed(0)}%，门限 ${band}°。表中箭头为基线到候选。`;
 const improvement=100*(1-winner.validation.score/holdout.score);
 $('tunerStatus').textContent=`已测试 ${tested} 组候选。独立验证代价降低 ${improvement.toFixed(1)}%。`;
}
function finishTune(run,result,message){
 if(tuner.run!==run)return;
 run.worker?.terminate();tuner.run=null;tuner.winner=result?.winner??null;
 $('runTuner').disabled=false;$('cancelTuner').disabled=true;
 $('tunerProgress').hidden=true;$('exportTuner').disabled=!tuner.winner;
 $('applyTuner').disabled=Boolean(api.port)||!tuner.winner;
 if(result)renderTuneReport(result);else $('tunerStatus').textContent=message;
}
$('runTuner').onclick=async()=>{
 if(tuner.run)return;
 const run={worker:null};tuner.run=run;tuner.winner=null;
 for(const id of ['runTuner','applyTuner','exportTuner'])$(id).disabled=true;
 $('cancelTuner').disabled=false;$('tunerReport').hidden=true;
 const progress=$('tunerProgress');progress.value=0;progress.hidden=false;
 $('tunerStatus').textContent='评估当前参数和算法。';
 const options={gains:selectedGains(),policy:api.pidPolicy,angle:Number($('tuneAngle').value),objective:$('tuneObjective').value};
 const update=(done,total)=>{
  progress.max=total;progress.value=done;
  $('tunerStatus').textContent=done===total?'验证入围候选的独立场景。':`测试候选 ${done} / ${total}`;
 };
 try{
  if(typeof Worker==='function'&&/^https?:$/.test(location.protocol)){
   const worker=new Worker('pid-tuner.js');run.worker=worker;
   worker.onmessage=({data})=>{
    if(tuner.run!==run)return;
    if(data.type==='progress')update(data.done,data.total);
    else finishTune(run,data.result,data.error);
   };
   worker.onerror=()=>finishTune(run,null,'后台测试启动失败，请刷新调试台后再试。');
   worker.postMessage(options);
  }else{
   await new Promise(resolve=>setTimeout(resolve,0));
   if(tuner.run!==run)return;
   const result=await T.tune({...options,onProgress:update,cancelled:()=>tuner.run!==run});
   finishTune(run,result,'测试已取消。');
  }
 }catch(e){finishTune(run,null,'自动测试失败。'+e.message);}
};
$('cancelTuner').onclick=()=>{if(tuner.run)finishTune(tuner.run,null,'测试已取消。');};
$('applyTuner').onclick=()=>{
 if(!tuner.winner||api.port)return;
 const {gains,policy}=tuner.winner.profile;
 stopAutoGains();setGainValues(gains);api.pidPolicy=policy;reset();api.paused=false;$('pause').textContent='暂停仿真';
 $('tunerStatus').textContent='候选算法与 PID 参数已应用到当前仿真。';
};
$('exportTuner').onclick=()=>{
 if(!tuner.winner)return;
 const url=URL.createObjectURL(new Blob([T.header(tuner.winner.profile)],{type:'text/plain'}));
 const link=document.createElement('a');link.href=url;link.download='pid_profile.h';link.click();
 setTimeout(()=>URL.revokeObjectURL(url),1000);
};
$('setpoint').oninput=()=>{$('spText').textContent=$('setpoint').value+'°';};
$('simCollective').oninput=()=>{$('collectiveText').textContent=$('simCollective').value+'%';};
$('mixDemo').onclick=()=>{
 if(api.pwmTrial)api.pwmTrial.immediate=null;
 $('simCollective').value='10';$('simCollective').oninput();$('profile').value='mixed';
 $('setpoint').value='30';$('setpoint').oninput();$('closed').checked=true;$('trace').value='u2';openPanel('Overview');
};
$('quantDemo').onclick=()=>{
 $('mixDemo').onclick();$('simCollective').value='7.9';$('simCollective').oninput();
 $('trace').value='pwmQuant';
};
$('pwmDemo').onclick=()=>{
 api.magCompareStart=null;api.magUntil=api.stillDemoUntil=0;api.sim=M.createSim();
 api.pwmTrial={immediate:M.createSim(false,0),tick:0,pulses:[],firstCommand:null,delay:null};
 $('trace').value='pwmResponse';openPanel('Overview');
 say('将用默认 PID 在 45% 基础输出下测试 22° 滚转阶跃。阶跃附近的脉宽可在「PWM 装载时序」回看。');
};
$('receiverReplay').onclick=()=>{
 api.receiverTrace=M.receiverReplay();
 $('trace').value='rcReplay';openPanel('Overview');
};
$('noise').oninput=()=>{$('noiseText').textContent=Number($('noise').value).toFixed(1)+'×';};
$('wind').oninput=()=>{$('windText').textContent=$('wind').value;};
const clearHeightStep=()=>{api.heightStep=null;$('altStepStats').hidden=true;};
$('simAlt').oninput=()=>{$('simAltText').textContent=$('simAlt').value+' m';clearHeightStep();};
$('altHold').onchange=clearHeightStep;
function syncHeightRange(){
 const input=$('simAlt');input.max=String(Math.min(100,Math.floor(M.altitudeCeiling-api.heightZero)));
 if(Number(input.value)>Number(input.max))input.value=input.max;
 input.oninput();
}
$('fusionView').onclick=()=>{$('trace').value='fusion';};
$('heightView').onclick=()=>{$('trace').value='height';};
$('gravityView').onclick=()=>{$('trace').value='gravity';openPanel('Overview');};
$('accelShock').onclick=()=>{
 if(api.pwmTrial)api.pwmTrial.immediate=null;
 api.accelUntil=api.t+3;$('gravityView').onclick();say('已加入 3 秒加速度方向干扰，观察重力权重下降和恢复。');
};
$('magDisturb').onclick=()=>{
 if(api.pwmTrial)api.pwmTrial.immediate=null;
 const selected=$('magFault').value;
 const biased=selected==='biasOffline'||selected==='longOffline';
 const duration=selected==='biasOffline'?4:selected==='longOffline'?8:2;
 const warmup=selected==='biasOffline'?8:biased?2:0;
 api.magFault=biased?'longOffline':selected;
 api.magStart=api.t+warmup;api.magUntil=api.magStart+duration;
 api.stillDemoUntil=biased?api.magUntil+12:0;
 if(biased||api.magCompareStart!==null)api.sim=simWithPolicy();
 api.magCompareStart=null;
 $('fusionView').onclick();
 say(biased?`静止台架演示已启动。罗盘先稳定 ${warmup} 秒，随后断流 ${duration} 秒并加入陀螺零偏。`:
  api.magFault==='offline'?'已模拟 2 秒罗盘断流。观察惯导维持和磁修正恢复。':'已施加 2 秒磁干扰。观察偏航变化和恢复状态。');
};
$('magFault').onchange=()=>{$('magDisturb').textContent=['offline','biasOffline','longOffline'].includes($('magFault').value)?'模拟断流':'模拟磁干扰';};
$('dDemo').onclick=()=>{
 $('magFault').value='biasOffline';$('magFault').onchange();$('magDisturb').onclick();
 $('trace').value='yawD';openPanel('Overview');
 say('静止 8 秒后注入 4 秒罗盘断流与临时陀螺零偏。观察罗盘恢复时两条 D 项曲线。');
};
$('magDelay').onclick=()=>{
 if(api.pwmTrial)api.pwmTrial.immediate=null;
 api.magUntil=api.stillDemoUntil=0;
 api.magCompareStart=api.t;api.sim=M.createSim(true);$('trace').value='magDelayCompare';
 say('罗盘样本延迟 50 ms。仿真先静置 2 秒，再进行三轴机动。点击重置可结束演示。');
};
function showHeightExperiment(){if($('trace').value!=='altDelayCompare')$('heightView').onclick();}
$('altStep').onclick=()=>{
 $('altHold').checked=true;$('simAlt').value='5';$('simAlt').oninput();showHeightExperiment();
 if(api.t>=Math.max(api.gustUntil,api.spikeUntil,api.baroOutageUntil,api.baroNoiseUntil,api.baroDelayUntil,api.imuGapUntil)){
  api.heightStep={t:api.t,start:null,target:api.heightZero+5,rise:null,inside:null,settle:null,overshoot:0,done:false};
  $('altStepStats').hidden=false;
 }
};
function recordHeightStep(vertical){
 const step=api.heightStep;
 if(!step||step.done)return;
 step.start??=vertical.truth;
 const distance=step.target-step.start;
 if(Math.abs(distance)<.2||!vertical.valid){clearHeightStep();return;}
 const t=api.t-step.t-.005,progress=(vertical.truth-step.start)/distance;
 if(step.rise===null&&progress>=.90)step.rise=t;
 step.overshoot=Math.max(step.overshoot,(progress-1)*Math.abs(distance));
 if(Math.abs(vertical.truth-step.target)<=.15){
  step.inside??=t;
  if(t-step.inside>=1)step.settle=step.inside;
 }else step.inside=step.settle=null;
 step.done=t>=12-1e-9;
}
$('altDisturb').onclick=()=>{clearHeightStep();api.gustUntil=api.t+.9;showHeightExperiment();say('已施加短时下沉扰动，观察高度恢复。');};
$('altPressure').onclick=()=>{clearHeightStep();api.spikeUntil=api.t+.135;$('heightView').onclick();say('已给气压计加入短时 30 Pa 偏移。观察估计高度与气压采样状态。');};
$('altOutage').onclick=()=>{
 clearHeightStep();
 api.baroOutageUntil=api.t+2.5;api.gustUntil=api.t+.9;
 $('trace').value='altCompare';say('已模拟 2.5 秒气压断流和短时下沉扰动。');
};
$('altNoise').onclick=()=>{
 clearHeightStep();
 api.baroNoiseUntil=api.t+6;$('trace').value='altCompare';
 say('已加入 6 秒气压波动，附加噪声标准差为 3 Pa。');
};
$('altDelay').onclick=()=>{
 clearHeightStep();
 api.baroDelayUntil=api.t+8;$('trace').value='altDelayCompare';
 say('接下来 8 秒的气压样本延迟 120 ms。可切换目标高度或施加下沉扰动，观察两种融合结果。');
};
$('imuGap').onclick=()=>{
 clearHeightStep();
 const duration=Number($('imuGapDuration').value);
 api.imuGapUntil=api.t+duration/1000;$('trace').value='height';
 say(`已注入 ${duration} ms IMU 掉样，查看姿态恢复状态和高度曲线。`);
};
$('magCalView').onclick=()=>{openPanel('Cal');$('magCapture').disabled?$('magDemo').focus():$('magCapture').focus();};
const currentSensor=()=>!api.port||api.stream&&performance.now()-api.auxRx<(radioLinks.includes(api.path)?1000:600)?api.aux:null;
const declination=()=>M.clamp(Number($('declination').value)||0,-180,180);
const headingOf=f=>attitudeReady(f)?M.heading(M.calibratedMag(f.aux?.mag,f.magCal),f.pose[0],f.pose[1],declination()):null;
const altitudeOf=f=>f?.vertical?(f.vertical.valid?f.vertical.estimate-api.heightZero:null):M.relativeHeight(f?.aux?.pa,api.pressureBase);
const fusedAltitude=(z,zero)=>z?.flags&2?M.relativeHeight(M.pressureForHeight(z.height,z.reference),zero):null;
const currentLiveAltitude=()=>api.stream&&api.latest?.t-(api.liveAltitude?.t??-Infinity)<.65?api.liveAltitude:null;
const barometerReady=v=>!v||(v.valid&&!v.baroRejected&&v.baroAge<=.24);
const currentGravity=()=>{
 const f=api.latest;
 if(!attitudeReady(f))return null;
 return f?.live?(api.stream&&f.t-(api.gravity?.t??-Infinity)<.6?api.gravity:null):f?.gravity;
};
$('altZero').onclick=()=>{
 const s=currentSensor();if(!s?.pa){say('请先等待气压计读数。',true);return;}
 if(!barometerReady(api.latest?.vertical)){say('等待有效气压样本后再设零。',true);return;}
 const z=currentLiveAltitude();
 const zero=(z?.flags&4)&&!(z.flags&8)?M.pressureForHeight(z.height,z.reference):s.pa;
 api.pressureBase=zero;api.pressureModel=s.model;
 if(api.latest?.vertical){
  api.heightZero=M.clamp(api.latest.vertical.estimate,0,M.altitudeCeiling);
  $('simAlt').value='0';syncHeightRange();refreshControls();
 }
 say('已将当前位置设为高度零点。');
};
$('export').onclick=()=>{
 if(!api.logs.length){say('还没有可导出的数据。',true);return;}
 const cols='source,t_s,flags,roll_deg,pitch_deg,yaw_deg,x_g,y_g,z_g,gx_dps,gy_dps,gz_dps,target_r_deg,target_p_deg,target_y_deg,truth_r_deg,truth_p_deg,truth_y_deg,m1_us,m2_us,m3_us,m4_us,ch1,ch2,ch3,ch4,ch5,ch6,mag_x_uT,mag_y_uT,mag_z_uT,heading_deg,pressure_pa,baro_temp_c,relative_alt_m,pressure_reference_pa,baro_model,fusion_flags,yaw_imu_deg,yaw_fused_deg,mag_innovation_deg,alt_target_m,alt_truth_m,vertical_speed_m_s,vertical_speed_est_m_s,baro_rejected_samples,collective_norm,request_roll,request_pitch,request_yaw,allocation_roll,allocation_pitch,allocation_yaw,accel_norm_g,gravity_residual_deg,gravity_weight,alt_baro_only_m,alt_sigma_m,vertical_accel_bias_m_s2,baro_age_s,alt_hold_active,live_alt_fused_m,live_vertical_speed_m_s,live_alt_sigma_m,live_alt_observation_age_s,live_alt_flags';
 const text=[cols+',pressure_noise_sigma_m,pressure_delay_ms,sim_alt_without_delay_compensation_m,yaw_trim_dps,mag_delay_ms,sim_yaw_at_arrival_deg,imu_bridge_count,sim_imu_coasting,sim_imu_suspended,roll_d,pitch_d,yaw_d,sim_yaw_d_from_angles,sim_pwm_joint_sum_error_us,sim_pwm_separate_sum_error_us,sim_m1_preload_us,sim_m2_preload_us,sim_m3_preload_us,sim_m4_preload_us,sim_roll_immediate_pwm_deg,roll_i,pitch_i,yaw_i',...api.logs.map(f=>[f.live?f.path:'sim',f.t,f.status,...f.pose,...f.raw,...f.gyro,...f.goal,...(f.truth||['','','']),...f.pwm,...(f.ch?.length?f.ch:['','','','','','']),...(f.aux?.mag||['','','']),headingOf(f),f.aux?.pa,f.aux?.temp,
  f.vertical?(f.vertical.valid?f.vertical.estimate-f.heightZero:null):M.relativeHeight(f.aux?.pa,f.zeroPa),f.zeroPa,f.aux?.model||'',f.fusion?.flags,f.fusion?.imu,f.fusion?.fused,f.fusion?.innovation,
  f.vertical?f.vertical.target-f.heightZero:null,f.vertical?f.vertical.truth-f.heightZero:null,
  f.vertical?.velocity,f.vertical?.valid?f.vertical.estimatedRate:null,f.vertical?.rejectedSamples,f.control?.base,
  ...(f.control?.requested||['','','']),...(f.control?.allocated||['','','']),f.gravity?.norm,f.gravity?.angle,f.gravity?.weight,
  f.vertical?f.vertical.baroHeight-f.heightZero:null,f.vertical?.sigma,f.vertical?.bias,
  Number.isFinite(f.vertical?.baroAge)?f.vertical.baroAge:null,f.vertical?Number(f.vertical.holdActive):null,
  fusedAltitude(f.altitude,f.zeroPa),f.altitude?.flags&2?f.altitude.rate:null,f.altitude?.flags&2?f.altitude.sigma:null,
  f.altitude?.flags&1?f.altitude.age:null,f.altitude?.flags,f.vertical?.pressureSigma??f.altitude?.pressureSigma,
  f.vertical?.pressureDelay??f.altitude?.pressureDelay,f.vertical?.uncorrectedHeight!=null?f.vertical.uncorrectedHeight-f.heightZero:null,
  f.fusion?.trim,f.fusion?.delay,f.fusion?.arrivalYaw,f.vertical?.imuBridges??f.altitude?.imuBridges,
  f.vertical?Number(f.vertical.imuCoasting):null,f.vertical?Number(f.vertical.imuSuspended):null,
  ...(f.control?.derivative??['','','']),f.control?.angleYawD,...(f.control?.quantization??['','']),
  ...(f.control?.pwmCommand??['','','','']),f.pwmResponse,...(f.control?.integral??['','',''])].join(','))].join('\r\n');
 const url=URL.createObjectURL(new Blob([text],{type:'text/csv'})),a=document.createElement('a');a.href=url;a.download='f401re-telemetry.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
};
function context(id){
 const c=$(id),{width:w,height:h}=c.getBoundingClientRect(),d=Math.min(devicePixelRatio,2);
 if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){c.width=Math.round(w*d);c.height=Math.round(h*d);}
 const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);x.clearRect(0,0,w,h);return {x,w,h};
}
function path(x,pts,color,weight=1,fill=false){
 if(!pts.length)return;x.beginPath();x.moveTo(...pts[0]);for(const p of pts.slice(1))x.lineTo(...p);x.lineWidth=weight;
 if(fill){x.closePath();x.fillStyle=color;x.fill();}else{x.strokeStyle=color;x.stroke();}
}
function drawMagCalibration(){
 const fit=api.magFit;
 $('magPlot').hidden=!fit;
 if(!fit)return;
 const {x,w,h}=context('magResidual');
 if(w<=0||h<=0)return;
 const {points,rawRms,rms,used}=fit,total=api.magSamples.length;
 const limit=Math.max(5,5*Math.ceil(Math.max(...points.map(p=>Math.max(Math.abs(p.raw),Math.abs(p.corrected))))/5));
 const left=38,right=w-10,top=10,bottom=h-24;
 const xx=i=>left+i/(total-1)*(right-left),yy=p=>(top+bottom)/2-p/(2*limit)*(bottom-top);
 x.font='10px Consolas';x.fillStyle='#405b50';x.textAlign='right';
 for(const v of [-limit,0,limit]){
  const y=yy(v);path(x,[[left,y],[right,y]],v?'#c3d7cb':'#759485');
  x.fillText(v+'%',left-4,y+3);
 }
 const kept=new Set(points.map(p=>p.index));
 for(let i=0;i<total;i++)if(!kept.has(i))path(x,[[xx(i),bottom],[xx(i),bottom-5]],'#a8b7ae');
 for(const [key,color] of [['raw','#a55327'],['corrected','#117954']]){
  let segment=[],last=-2;
  for(const p of points){
   if(p.index!==last+1){path(x,segment,color,1.4);segment=[];}
   segment.push([xx(p.index),yy(p[key])]);last=p.index;
  }
  path(x,segment,color,1.4);
 }
 x.textAlign='center';x.fillText('采集顺序',w/2,h-4);
 $('magSummary').textContent=`同一批 ${used} / ${total} 组有效样本 · RMS ${(100*rawRms).toFixed(2)}% → ${(100*rms).toFixed(2)}% · 底部短线标出剔除样本`;
}
function model(frame){
 const {x,w,h}=context('model'),rgb=(frame?.pose||[0,0,0]).map(v=>v*M.rad),[r,p,j]=rgb;
 const glow=x.createRadialGradient(w*.52,h*.48,0,w*.52,h*.48,Math.max(w,h)*.6);
 glow.addColorStop(0,'#172c3a');glow.addColorStop(.65,'#101a26');glow.addColorStop(1,'#0a131d');
 x.fillStyle=glow;x.fillRect(0,0,w,h);
 const scale=Math.min(w*.148,h*.26),at=(a,b,z=0,body=true)=>{
  if(body){[b,z]=[b*Math.cos(r)-z*Math.sin(r),b*Math.sin(r)+z*Math.cos(r)];[a,z]=[a*Math.cos(p)+z*Math.sin(p),-a*Math.sin(p)+z*Math.cos(p)];
   [a,b]=[a*Math.cos(j)-b*Math.sin(j),a*Math.sin(j)+b*Math.cos(j)];}
  const dist=6/(6+.3*a+.40*b-.23*z);
  return [w*.51+(a*.94-b*.48)*scale*dist,h*.53+(a*.21+b*.37-z*.88)*scale*dist];
 };
 for(let k=-4;k<=4;k++){path(x,[at(-4.3,k,-.76,false),at(4.3,k,-.76,false)],k===0?'#365367':'#203142');path(x,[at(k,-4.3,-.76,false),at(k,4.3,-.76,false)],k===0?'#365367':'#203142');}
 const compass=(radius,color)=>path(x,Array.from({length:73},(_,k)=>at(radius*Math.cos(k*Math.PI/36),radius*Math.sin(k*Math.PI/36),-.73,false)),color,1);
 compass(2.4,'#486375');compass(2.55,'#2a4355');
 for(let j=0;j<24;j++){const a=j*Math.PI/12,c=Math.cos(a),s=Math.sin(a);path(x,[at(2.40*c,2.40*s,-.73,false),at((j%6===0?2.62:2.51)*c,(j%6===0?2.62:2.51)*s,-.73,false)],j%6===0?'#658a9d':'#395366');}
 const hubs=[[-1.26,-1.14],[1.26,-1.14],[1.26,1.14],[-1.26,1.14]];
 for(const [i,[a,b]] of hubs.entries()){
  path(x,[at(0,0,.04),at(a,b,.04)],'#06101a',13);path(x,[at(0,0,.13),at(a,b,.13)],'#648ba3',8);path(x,[at(0,0,.16),at(a,b,.16)],'#a0c5d5',2);
  const disk=Array.from({length:40},(_,j)=>at(a+Math.cos(j*Math.PI/20)*.49,b+Math.sin(j*Math.PI/20)*.49,.19));
  path(x,disk,i<2?'#7eead76b':'#769aeb60',1);path(x,disk,i<2?'#1e464a72':'#232e5f69',1,true);
  const f=(frame?.pwm[i]>0?frame.t*(5+frame.pwm[i]/150):0)+i*.63;
  for(let k=0;k<2;k++){const a0=f+k*Math.PI*.5,dx=Math.cos(a0)*.43,dy=Math.sin(a0)*.43;path(x,[at(a-dx,b-dy,.20),at(a+dx,b+dy,.20)],i<2?palette[0]:palette[2],1.8);}
  const point=at(a,b,.27);x.fillStyle='#eff8ff';x.beginPath();x.arc(...point,3,0,Math.PI*2);x.fill();x.font='10px Consolas';x.fillText('M'+(i+1),point[0]+6,point[1]-4);
 }
 const hull=[[-.53,-.56],[.53,-.56],[.57,.49],[-.57,.49]];
 path(x,hull.map(a=>at(...a,-.07)),'#0c222d',1,true);
 path(x,hull.map(a=>at(...a,.14)),'#386574',1,true);
 path(x,[at(0,-.66,.19),at(.22,-.30,.19),at(-.22,-.30,.19)],'#ffcb8f',1,true);
 path(x,[at(-.38,-.26,.19),at(.38,-.26,.19),at(.38,.36,.19),at(-.38,.36,.19)],'#58c4aa',1,true);
 path(x,[at(-.17,-.12,.20),at(.17,-.12,.20),at(.17,.19,.20),at(-.17,.19,.20)],'#10293c',1,true);
 x.font='10px Consolas';x.fillStyle='#abc7df';x.fillText('M1–M4  /  BODY AXES',12,18);
}
let lastLegend='';
function chart(){
 const {x,w,h}=context('history'),trace=$('trace').value,index=trace==='pwmResponse'?0:Number(trace);
 const rcReplay=trace==='rcReplay';
 if(rcReplay&&!api.receiverTrace)api.receiverTrace=M.receiverReplay();
 const pwmTiming=trace==='pwmTiming'&&!api.port,pwmResponse=trace==='pwmResponse'&&!api.port;
 const captured=pwmTiming&&api.pwmTrial?.pulses.length?api.pwmTrial.pulses:null;
 const log=rcReplay?api.receiverTrace:pwmTiming?(captured??api.pwmHistory):api.history;
 const quantization=trace==='pwmQuant'&&!api.port;
 const pwm=trace==='pwm'||(Boolean(api.port)&&(trace==='pwmQuant'||trace==='pwmTiming'));
 const delayCompare=trace==='altDelayCompare',compare=trace==='altCompare',hs=trace==='heading';
 const magDelayView=trace==='magDelayCompare'&&!api.port;
 const alt=trace==='height'||compare||delayCompare,yaw=trace==='fusion'||trace==='magDelayCompare',allocation=trace.startsWith('u'),gravity=trace==='gravity',derivative=trace==='yawD';
 const integral=trace==='rollI',term=derivative||integral;
 const axis=Number(trace.slice(1)),liveComparison=alt&&Boolean(api.port&&api.liveAltitude),sparse=yaw||allocation||term||gravity||liveComparison;
 const truth=!api.port,spec=rcReplay?[
  ['SBUS 已确认',palette[0],f=>f.status&1?2.7:2.15],
  ['PWM 使能',palette[1],f=>f.status&2?1.7:1.15],
  ['失控帧或超时',palette[2],f=>f.status&8?.7:.15]
 ]:pwmTiming?[
  ['M1 预装载',palette[1],f=>f.command,[6,4]],['M1 已生效',palette[0],f=>f.applied]
 ]:pwmResponse?[
  ['50 Hz 装载',palette[0],f=>f.pwmResponse===undefined?null:f.truth[0]],
  ['每次计算即生效',palette[1],f=>f.pwmResponse,[6,4]],
  ['目标',palette[2],f=>f.pwmResponse===undefined?null:f.goal[0],[2,4]]
 ]:quantization?[
  ['组合取整',palette[0],f=>f.control?.quantization?.[0]],['逐路取整',palette[1],f=>f.control?.quantization?.[1],[6,4]]
 ]:integral?[['滚转 I 项',palette[0],f=>f.control?.integral?.[0]]]:derivative?[
  ['陀螺角速度',palette[0],f=>f.control?.derivative?.[2]],
  ...(truth?[['融合角差分',palette[1],f=>f.control?.angleYawD,[6,4]]]:[])
 ]:gravity?[['重力观测权重',palette[0],f=>f.gravity?100*f.gravity.weight:null]]:hs?[['磁航向',palette[0],headingOf]]:liveComparison?[
  ['气压＋惯性',palette[0],f=>fusedAltitude(f.altitude,api.pressureBase)],['气压估计',palette[1],altitudeOf,[6,4]]
 ]:alt?[
  [truth?(delayCompare?'按采样时刻融合':'气压＋惯性'):'气压估计',palette[0],altitudeOf],...(truth?[
   [delayCompare?'按接收时刻融合':compare?'仅气压读数':'目标高度',palette[1],
    f=>f.vertical&&!(delayCompare&&f.vertical.uncorrectedHeight===null)?
      (delayCompare?f.vertical.uncorrectedHeight:compare?f.vertical.baroHeight:f.vertical.target)-api.heightZero:null,[6,4]],
   ['仿真真值',palette[2],f=>f.vertical?f.vertical.truth-api.heightZero:null,[2,4]]
 ]:[])]:magDelayView?[
  ['按采样时刻融合',palette[0],f=>f.fusion?.arrivalYaw!=null?f.fusion.fused:null],
  ['按接收时刻融合',palette[1],f=>f.fusion?.arrivalYaw,[6,4]],
  ['仿真真值',palette[2],f=>f.fusion?.arrivalYaw!=null?f.truth?.[2]:null,[2,4]]
 ]:yaw?[
  ['惯导＋罗盘',palette[0],f=>f.fusion?.fused],['仅惯导',palette[1],f=>f.fusion?.imu,[6,4]],
  ...(truth?[['仿真真值',palette[2],f=>f.truth?.[2],[2,4]]]:[])
 ]:allocation?[
  ['PID 请求',palette[1],f=>f.control?.requested[axis],[6,4]],['已分配',palette[0],f=>f.control?.allocated[axis]]
 ]:
 pwm?[0,1,2,3].map(i=>['M'+(i+1),palette[i],f=>f.pwm[i]||null]):
 [['目标',palette[1],f=>f.goal[index]],['解算',palette[0],f=>attitudeReady(f)?f.pose[index]:null],...(truth?[['仿真真值',palette[2],f=>f.truth?.[index]]]:[])];
 const span=rcReplay?1.6:pwmTiming?.12:12;
 const start=rcReplay?0:captured?captured[0].t:Math.max(0,(log.at(-1)?.t||0)-span);
 const range=alt||yaw||term||pwmTiming?spec.flatMap(([, ,fn])=>log.filter(f=>f.t>=start-1e-9).map(fn).filter(Number.isFinite)):[];
 const dLimit=term?Math.max(.01,Math.ceil(100*Math.max(0,...range.map(Math.abs)))/100):0;
 const l=47,t=13,r=w-9,b=h-24;
 const lower=rcReplay?0:pwmTiming?Math.min(...(range.length?range:[1090]))-2:pwmResponse?-5:quantization?-2:term?-dLimit:hs||gravity?0:alt?Math.min(-1,Math.floor(Math.min(0,...range)-.1)):yaw?Math.floor(Math.min(-5,...range)/5)*5:allocation?-.6:pwm?980:index===2?-180:-60;
 const upper=rcReplay?3:pwmTiming?Math.max(...(range.length?range:[1090]))+2:pwmResponse?35:quantization?2:term?dLimit:gravity?100:hs?360:alt?Math.max(2,Math.ceil(Math.max(0,...range)+.1)):yaw?Math.ceil(Math.max(5,...range)/5)*5:allocation ? .6 : pwm?1220:index===2?180:60;
 const yy=v=>b-(v-lower)/(upper-lower)*(b-t),xx=v=>l+(v-start)/span*(r-l);
 x.font='10px Consolas';x.fillStyle='#a6bdce';x.textAlign='right';
 if(rcReplay){
  const labels=['故障','PWM','SBUS'];
  labels.forEach((label,i)=>{
   const y=yy(i+.42);path(x,[[l,y],[r,y]],'#32483e');x.fillText(label,l-5,y+3);
  });
 }else for(let k=0;k<5;k++){const v=lower+(upper-lower)*k/4,y=yy(v);path(x,[[l,y],[r,y]],'#32483e');x.fillText(term?v.toFixed(3):allocation?v.toFixed(1):v.toFixed(0)+(pwmTiming||quantization?'µs':gravity?'%':pwm?'':alt?'m':'°'),l-5,y+3);}
 if(!rcReplay&&!pwm&&!pwmTiming&&!hs)path(x,[[l,yy(0)],[r,yy(0)]],'#567163',1);
 const grids=rcReplay?8:6;
 x.textAlign='center';for(let k=0;k<=grids;k++){const v=start+k*span/grids,a=xx(v);path(x,[[a,t],[a,b]],'#293f35');x.fillText(rcReplay?`${k*200}`:pwmTiming?`${k*20}ms`:`${v.toFixed(0)}s`,a,b+14);}
 x.save();x.beginPath();x.rect(l,t,r-l,b-t);x.clip();
 for(const [,col,fn,dash] of spec){
  x.setLineDash(dash||[]);let pts=[],previous=null,previousTime;
  for(const f of log){const v=fn(f);
   if(!Number.isFinite(v)){
    if(!sparse||((allocation||term)&&f.live&&!(f.status&4))||(liveComparison&&f.altitude&&!(f.altitude.flags&2))){path(x,pts,col,1.65);pts=[];previous=null;}
    continue;
   }
   if((hs||yaw||index===2)&&previous!==null&&Math.abs(v-previous)>180||sparse&&f.t-previousTime>.45){path(x,pts,col,1.65);pts=[];}
   if((pwmTiming||rcReplay)&&previous!==null)pts.push([xx(f.t),yy(previous)]);
   pts.push([xx(f.t),yy(v)]);previous=v;previousTime=f.t;
  }path(x,pts,col,1.65);}
 x.restore();
 const key=spec.map(a=>a[0]).join();
 if(key!==lastLegend){lastLegend=key;$('legend').replaceChildren(...spec.map(([name,c])=>{const node=document.createElement('span'),line=document.createElement('i');line.style.background=c;node.append(line,document.createTextNode(name));return node;}));}
 const set=(id,value)=>{const el=$(id);if(el.textContent!==value)el.textContent=value;};
 set('chartWindow',rcReplay?'C 回放 · ms':pwmTiming?(captured?'阶跃短窗 · 120 ms':'最近 120 ms'):'最近 12 s');
 if(rcReplay){
  const stops=log.filter((f,i)=>i&&(log[i-1].status&2)&&!(f.status&2)).map(f=>Math.round(1000*f.t));
  set('errorMetric',`PWM 关闭 ${stops.join(' / ')} ms`);
 }else if(yaw&&truth){
  let corrected=0,baseline=0,count=0;
  for(const f of log){
   const other=magDelayView?f.fusion?.arrivalYaw:f.fusion?.imu;
   if(f.t<start||!f.truth||other==null||f.fusion.fused==null)continue;
   corrected+=M.wrap(f.fusion.fused-f.truth[2])**2;
   baseline+=M.wrap(other-f.truth[2])**2;count++;
  }
  const before=magDelayView?'接收时刻':'仅惯导',after=magDelayView?'采样时刻':'融合';
  set('errorMetric',count?`RMS · ${before} ${Math.sqrt(baseline/count).toFixed(2)}° → ${after} ${Math.sqrt(corrected/count).toFixed(2)}°`:'等待仿真数据');
 }
 else if(yaw)set('errorMetric',$('fusionState').textContent);
 else if(gravity)set('errorMetric',$('gravityStatus').textContent);
 else if(pwmTiming){
  const d=api.pwmTrial?.delay,p=log.at(-1);
  set('errorMetric',d!=null?`阶跃装载延迟 ${d} ms`:p?`${p.command} / ${p.applied} µs`:'等待仿真');
 }
 else if(pwmResponse){
  const latest=log.findLast(f=>f.t>=start&&f.pwmResponse!==undefined);
  set('errorMetric',latest?`响应差 ${Math.abs(latest.truth[0]-latest.pwmResponse).toFixed(2)}°`:'点击「比较 PWM 更新节拍」');
 }
 else if(quantization){
  const errors=api.latest?.control?.quantization;
  set('errorMetric',errors?`总误差 ${errors.map(x=>x.toFixed(2)).join(' / ')} µs`:'等待仿真');
 }
 else if(liveComparison){
  const z=currentLiveAltitude();
  set('errorMetric',z?.flags&2?'融合 σ '+z.sigma.toFixed(2)+' m':'等待融合高度');
 }
 else if(delayCompare&&api.latest?.vertical){
  const f=api.latest.vertical;
  const a=f.valid?Math.abs(f.estimate-f.truth).toFixed(2):'—';
  const b=f.uncorrectedHeight!=null?Math.abs(f.uncorrectedHeight-f.truth).toFixed(2):'—';
  set('errorMetric',`高度误差 ${a} / ${b} m`);
 }
 else if(compare&&api.latest?.vertical)set('errorMetric','融合 σ '+api.latest.vertical.sigma.toFixed(2)+' m');
 else if(allocation||term){
  const latest=api.latest;
  const a=latest?.live?(api.stream&&latest.t-(api.control?.t??-Infinity)<.6?api.control:null):latest?.control;
  if(term){
   const label=integral?'I':'D',value=integral?a?.integral?.[0]:a?.derivative?.[2];
   set('errorMetric',Number.isFinite(value)?`${label} ${value.toFixed(4)}`:`等待 ${label} 项遥测`);
  }else set('errorMetric',a?'基础 '+Math.round(a.base*100)+'% · 削减 '+Math.abs(a.requested[axis]-a.allocated[axis]).toFixed(3):'等待分配遥测');
 }
 else if(hs||alt){const value=currentSensor()?spec[0][2](api.latest):null;set('errorMetric',Number.isFinite(value)?value.toFixed(hs?0:1)+(hs?'°':' m'):'等待读数');}
 else if(pwm){const active=api.latest?.pwm.filter(v=>v>0)||[];set('errorMetric',active.length?Math.min(...active).toFixed(0)+'–'+Math.max(...active).toFixed(0)+' µs':'无脉冲');}
 else{const valid=log.filter(f=>f.t>=start&&attitudeReady(f)),squares=valid.reduce((s,f)=>{const e=f.goal[index]-f.pose[index];return s+(index===2?M.wrap(e):e)**2;},0);
 set('errorMetric',valid.length?'RMS '+Math.sqrt(squares/valid.length).toFixed(1)+'°':'RMS —');}
}
function ui(){
 const f=api.latest;metrics.forEach((e,i)=>e.textContent=attitudeReady(f)?f.pose[i].toFixed(1)+'°':'—');
 const step=api.heightStep;
 if(step){
  const time=t=>t===null?(step.done?'12 s 内未达到':'—'):`${t.toFixed(2)} s`;
  $('altRise').textContent=time(step.rise);
  $('altPeak').textContent=`${step.overshoot.toFixed(2)} m`;
  $('altSettle').textContent=time(step.settle);
  $('altStepHint').textContent=`基于仿真真值 · 稳定带 ±0.15 m，持续 1 s 确认 · ${step.done?'12 s 记录完成':`记录中 ${Math.min(12,api.t-step.t).toFixed(1)} / 12 s`}`;
 }
 $('runstate').textContent=api.port?(api.stream?`${linkName[api.path]} 实时`:'等待输入'):api.paused?'已暂停':'运行中';
 const trace=$('trace').value;
 const binary=api.sppBinary;
 $('channels').textContent=binary?`AA FF · ${[...binary.ids].sort().map(id=>id.toString(16).padStart(2,'0')).join(' / ')} · ${binary.total} 帧通过校验${performance.now()-api.rxTime>1800?' · 等待新数据':''}`:
  trace==='magDelayCompare'&&!api.port?'两路融合使用同一组惯性数据和延迟 50 ms 的磁场样本。':
  trace==='rcReplay'?'横轴为毫秒。依次注入 CH5 临界抖动、同批失控帧、停帧和 J6 断开。曲线由固件 C 状态机生成。':
  (trace==='fusion'||trace==='magDelayCompare')?(api.port?'两条曲线使用同一组惯性数据。':'仿真注入陀螺零偏。短时磁干扰可在下方触发。'):
  trace==='height'?(api.port?'实物高度相对于气压零点。':'调节目标高度，或在达到目标后施加下沉扰动。'):
  trace==='altDelayCompare'&&!api.port?'两路融合使用相同的惯性和气压数据。虚线按气压到达时刻校正。':
  (trace==='altCompare'||trace==='altDelayCompare')?(api.port?(api.liveAltitude?'两路实物高度共用调试台零点。':'等待固件发送融合高度。'):'两种估计使用同一条仿真轨迹与气压数据。'):
  trace==='gravity'?'零权重时，滚转和俯仰由陀螺维持。':
  trace==='pwmQuant'?(api.port?'显示实物遥测的四路整数脉宽。':'纵轴为四路脉宽之和减去理想总脉宽。两条曲线使用同一组混控命令。'):
  trace==='pwmTiming'?(api.port?'实物遥测显示固件计算的四路脉宽。':'四路在 20 ms 边界一起生效。演示会保留阶跃附近的短窗。'):
  trace==='pwmResponse'?(api.port?'显示实物滚转测量与目标。':'用相同 PID 和 22° 阶跃比较两种更新节拍的滚转真值。'):
  trace==='rollI'?'显示限幅与分配前的滚转 I 分量。目标变化期间按指令方向调节积分权重。':
  trace==='yawD'?(api.port?'台架 PWM 启用时显示分配前的偏航 D 项。':'两条曲线使用同一姿态、同一 Kd。虚线用相邻融合角做差分。'):
  trace.startsWith('u')?(api.port?'台架 PWM 启用时显示归一化请求和分配结果。':'输出受限时优先保留滚转、俯仰，并反馈积分器。'):
  f?.ch.length?(f.status&128?'遥控输入 '+f.ch.slice(0,4).map((v,i)=>'CH'+(i+1)+' '+(v?v+' µs':'—')).join('   ·   '):
   'SBUS '+f.ch.map((v,i)=>'CH'+(i+1)+' '+v).join('   ·   ')):'可切换四路 PWM 视图。无脉冲时曲线留空。';
 $('hwStatus').textContent=!api.port?'等待连接':!api.stream?'暂无有效帧':['MPU '+(f.status&1?'正常':'离线'),
  (f.status&128?'遥控 PWM ':'SBUS ')+(f.status&2?'正常':'失联'),
  ...(f.status&128?[f.status&8?(f.status&4?'固定停机脉冲输出中':'固定停机脉冲关闭'):'电调输出锁定']:['J6 '+(f.status&8?'闭合':'断开'),'PWM '+(f.status&4?'输出':'关闭')]),
  ...(radioLinks.includes(api.path)?[f.status&32?'无线可写':'无线只读 · JP8 断开']:[])].join(' · ');
 const status=(id,v,kind='')=>{const el=$(id);if(el.textContent!==v)el.textContent=v;if(el.dataset.kind!==kind)el.dataset.kind=kind;};
 const bits=f?.live&&api.stream?f.status:0;
 const diagnostics=bits&128?api.boardDiagnostics:null;
 $('boardDiagnostics').hidden=!diagnostics;
 if(diagnostics){
  const {scl,sda,imu,address,error,edges,high,period,captureMode}=diagnostics;
  const hex=n=>'0x'+n.toString(16).toUpperCase();
  const ch3=captureMode?` · PB10 ${captureMode===1?'TIM2':'EXTI'} · CH3 高电平 ${high||'—'} / 周期 ${period||'—'} µs`:'';
  status('boardDiagnostics',`I²C SCL=${scl} SDA=${sda} · MPU ${imu?hex(imu):'未识别'} · 最近错误 ${error?`${hex(address)} / ${hex(error)}`:'无'} · CH1–CH4 捕获边沿 ${edges.join(' / ')}${ch3}`);
 }
 const g=currentGravity();
 status('gravityStatus',g?`${g.norm.toFixed(2)} g · 方向差 ${g.angle.toFixed(1)}° · 权重 ${Math.round(100*g.weight)}%`:'等待重力观测',g?(g.weight>.75?'ok':'warn'):'');
 const receiverLabel=bits&128?'遥控 PWM':'SBUS';
 status('linkState',api.port?(api.stream?`遥测在线 · ${receiverLabel}${bits&2?'正常':'待机'}`:'等待遥测'):'虚拟链路',api.stream?(bits&2?'ok':'warn'):'');
 const recovering=Boolean(api.port?bits&64:f?.imuStatus&2);
 const imuLabel=recovering?'等待姿态恢复':api.port?(bits&1?(bits&16?'MPU6050 就绪':'MPU6050 静校中'):'等待传感器'):
  (f&&!attitudeReady(f)?'模拟 IMU 掉样':'MPU6050 模型');
 status('imuState',imuLabel,recovering?'warn':bits&16?'ok':api.port?'warn':'');
 status('outState',api.port?(api.stream?(bits&4?'PWM 正在输出':'PWM 已关闭'):'PWM 状态待确认'):'仅仿真',bits&4||api.port&&!api.stream?'warn':'');
 const t=f?.t||0,mm=String(Math.floor(t/60)).padStart(2,'0'),ss=(t%60).toFixed(1).padStart(4,'0');
 status('sessionClock',mm+':'+ss);
 status('faceCount',samples.filter(Boolean).length+' / 6 面');
 const a=currentSensor(),hdg=a&&f?headingOf({...f,aux:a}):null;
 const sensorName=a?.model===5611?'MS5611':a?.model?'BMP'+a.model:'气压计';
 if(api.pane==='Tune'&&api.port){
  const live=Boolean(f?.live&&api.stream),q2=Boolean(bits&128);
  const elapsed=live?` · ${f.t.toFixed(2)} s`:'';
  status('sampleLink',live?linkName[api.path]+elapsed:api.sppBinary?'旧版二进制帧':'等待实时遥测',live?'ok':'warn');
  status('sampleRcTitle',q2||!live?'R8EF 遥控 PWM':'SBUS 遥控输入');
  status('sampleRcState',live?(bits&2?'接收正常':'等待有效输入'):'等待信号',bits&2?'ok':'warn');
  status('sampleBaro',live&&a?.pa?`${sensorName} · ${(a.pa/100).toFixed(2)} hPa · ${a.temp.toFixed(2)} °C`:
    live?`${sensorName} · 未收到有效气压`:'气压计 · 等待实时遥测',live&&a?.pa?'ok':'warn');
  const vectors=[
   ['acc',live&&bits&1?f.raw:null,3],
   ['gyro',live&&bits&1?f.gyro:null,2],
   ['mag',live?a?.mag:null,2]
  ];
  for(const [prefix,values,digits] of vectors){
   for(const [axis,suffix] of ['X','Y','Z'].entries()){
    const v=values?.[axis];status(prefix+suffix,Number.isFinite(v)?v.toFixed(digits):'—');
   }
  }
  for(const [i,channel] of samplesByChannel.entries()){
   const v=live?f.ch[i]:0;
   channel.value.textContent=v?`${v}${q2?' µs':''}`:'—';
   channel.meter.hidden=!v;
   if(v){channel.meter.min=q2?900:0;channel.meter.max=q2?2100:2047;channel.meter.value=v;}
  }
 }
 const vertical=f?.vertical,z=currentLiveAltitude();
 const baroAlt=vertical?altitudeOf(f):M.relativeHeight(a?.pa,api.pressureBase);
 const liveFused=fusedAltitude(z,api.pressureBase);
 const comparison=attitudeReady(f)?(api.port?(api.stream&&f.t-(api.fusion?.t??-Infinity)<.6?api.fusion:null):f.fusion):null;
 const fusionFlags=comparison?.flags??0;
 const fusionText=!comparison?'等待融合遥测':!(fusionFlags&1)?'等待写入罗盘校准':
  fusionFlags&16?(fusionFlags&4?'罗盘缓慢对准':'确认恢复的磁场'):
  fusionFlags&32?'偏航对准 · 暂停零偏学习':
  fusionFlags&4?'磁场参与修正':fusionFlags&8?'磁干扰 · 惯导维持':fusionFlags&2?'磁修正暂停 · 惯导维持':'等待有效磁场';
 const reading=(id,val,unit,places)=>status(id,Number.isFinite(val)?val.toFixed(places)+unit:'—');
 status('fusionState',fusionText,fusionFlags&56?'warn':fusionFlags&4?'ok':'');
 reading('imuYaw',comparison?.imu,'°',1);reading('fusedYaw',comparison?.fused,'°',1);
 reading('yawDelta',comparison?M.wrap(comparison.fused-comparison.imu):null,'°',1);
 const trim=fusionFlags&2?comparison?.trim:null;
 const magDelay=comparison?.delay;
 const magNotes=[Number.isFinite(trim)?`偏航零偏补偿 ${trim.toFixed(2)} °/s`:'',
                 magDelay>0?`罗盘采样至读取约 ${magDelay} ms`:''].filter(Boolean);
 $('yawTrim').hidden=!magNotes.length;
 if(magNotes.length)status('yawTrim',magNotes.join(' · '));
 status('altPanelTitle',api.port?'垂直融合遥测':'BMP280 定高仿真');
 status('heightValueLabel',api.port?'气压相对高度':'相对高度');
 status('altEstimateLabel',api.port&&liveFused===null?'气压估计高度':'融合估计高度');
 reading('baroEstimate',liveFused??baroAlt,' m',2);reading('altError',vertical?.holdActive?vertical.target-vertical.estimate:null,' m',2);
 reading('verticalSpeed',vertical?(vertical.valid?vertical.estimatedRate:null):(z?.flags&2?z.rate:null),' m/s',2);
 const freshness=vertical?.baroAge;
 const imuSuspended=vertical?.imuSuspended??Boolean(z?.flags&32),imuCoasting=vertical?.imuCoasting??Boolean(z?.flags&16);
 const imuBridges=vertical?.imuBridges??z?.imuBridges;
 const imuNote=imuSuspended?'IMU 超时，融合暂停。等待有效 IMU 和 3 个连续一致的新气压样本。':
  imuCoasting?'IMU 短时掉样，使用恒速预测。':imuBridges>0?`已跨越 ${imuBridges} 次短时 IMU 掉样。`:'';
 const liveNote=z&&!(z.flags&32)?(z.flags&2?(z.flags&4?(z.flags&8?'已跳过异常气压读数。':''):`气压参考已 ${z.age.toFixed(1)} s 未更新，使用惯性预测。`):
  (z.flags&1?'融合暂停，等待 IMU 和新的气压样本。':'等待 IMU 静校完成和气压参考。')):'';
 const baroNote=imuSuspended?'':api.port?liveNote:freshness===Infinity?'等待气压参考。':freshness>M.baroBridgeLimit?'气压参考过期，暂停定高闭环。':
  freshness>.24?`气压参考已 ${freshness.toFixed(1)} s 未更新，使用惯性预测。`:
  vertical?.rejectedSamples?'已跳过 '+vertical.rejectedSamples+' 个异常气压样本。':'';
 const pressureSigma=vertical?.pressureSigma??z?.pressureSigma;
 const pressureDelay=vertical?.pressureDelay??z?.pressureDelay;
 const pressureFresh=vertical?vertical.pa!==null:Boolean(z?.flags&4);
 const noiseNote=pressureFresh&&pressureSigma>.10?`气压等效高度噪声 σ ${pressureSigma.toFixed(2)} m，已降低气压权重。`:'';
 const delayNote=pressureDelay>0&&pressureFresh?`气压采样至读取约 ${pressureDelay} ms。`:'';
 const baroStatus=[imuNote,baroNote,noiseNote,delayNote].filter(Boolean).join(' ');
 $('baroFilter').hidden=!baroStatus;
 status('baroFilter',baroStatus);
 reading('headingValue',hdg,'°',0);reading('heightValue',baroAlt,' m',1);
 reading('pressureValue',a?.pa?a.pa/100:null,' hPa',1);reading('tempValue',a?.temp,' °C',1);
 status('baroLabel',a?.pa?sensorName+(api.port?' · 实物':' · 仿真'):'等待气压数据');
 status('baroState',a?.pa?sensorName+(api.port?' · 正常采样':' · 仿真样本'):'未收到气压数据',a?.pa?'ok':'warn');
 status('magState',a?.mag?(api.port?'HMC5883L · 正常采样':'模拟三轴磁场'):'未收到罗盘数据',a?.mag?'ok':'warn');
 status('magRaw',a?.mag?a.mag.map((v,i)=>'XYZ'[i]+' '+v.toFixed(1)).join(' / ')+' µT':'X — / Y — / Z —');
 status('pressureRef',api.pressureBase?'零点 '+(api.pressureBase/100).toFixed(2)+' hPa':'零点 —');
 $('altZero').disabled=!a?.pa||!barometerReady(vertical);
}
let last=performance.now(),acc=0,lastDraw=0,count=0;
function frame(now){
 const dt=Math.min((now-last)*.001,.06);last=now;
 if(!api.paused&&!api.port){
  acc+=dt;const g=selectedGains(),max=Number($('setpoint').value),profile=$('profile').value,mode=Number($('axis').value)||0;
  const base=Number($('simCollective').value)/100;
  while(acc>=.005){
   acc-=.005;api.t+=.005;
   const step=api.t<.8?0:Math.floor((api.t-.8)/4)%2?-1:1;
   const goal=[0,0,0];
   if(profile==='mixed'){goal[0]=M.clamp(max,-25,25)*step;goal[1]=M.clamp(.8*max,-25,25)*step;goal[2]=max*step;}
   else goal[mode]=max*(profile==='step'?step:profile==='wave'?Math.sin(api.t*1.35):1);
   const still=api.t<api.stillDemoUntil;
   const magFault=api.t>=api.magStart&&api.t<api.magUntil?api.magFault:false;
   const timing=api.magCompareStart!==null;
   const trial=api.pwmTrial;
   const pwmTrialActive=Boolean(trial?.immediate);
   const verticalAcceleration=api.vertical.imuAcceleration();
   const imuOnline=api.t>api.imuGapUntil+1e-9;
   let f;
   if(pwmTrialActive){
    const stepTarget=[trial.tick>=401?22:0,0,0];
    f=api.sim.step(.005,stepTarget,M.gains,0,0,true,M.simAccelCal,M.demoMagCal,false,.45,0,0,verticalAcceleration,imuOnline);
    f.pwmResponse=trial.immediate.step(.005,stepTarget,M.gains,0,0,true,M.simAccelCal,M.demoMagCal,false,.45,0,0,verticalAcceleration,imuOnline).truth[0];
   }else if(timing)f=api.sim.step(.005,M.magCompareTarget(api.t-api.magCompareStart),M.gains,0,0,true,M.simAccelCal,
    M.demoMagCal,false,.45,0,0,verticalAcceleration,imuOnline);
   else f=api.sim.step(.005,still?[0,0,0]:goal,g,still?0:Number($('noise').value),still?0:Number($('wind').value),
      !still&&$('closed').checked,api.fitActive??M.simAccelCal,api.simMagCal,magFault,base,
      !still&&api.t<api.accelUntil?20:0,0,verticalAcceleration,imuOnline);
   const pulse={t:api.t-.005,command:f.control.pwmCommand[0],applied:f.pwm[0]};
   api.pwmHistory.push(pulse);
   if(api.pwmHistory.length>25)api.pwmHistory.shift();
   if(pwmTrialActive){
    if(trial.tick>=398&&trial.tick<=422)trial.pulses.push(pulse);
    if(trial.tick===400)trial.initialPulse=pulse.applied;
    if(trial.tick>=401&&trial.delay===null){
     if(trial.firstCommand===null&&pulse.command!==trial.initialPulse)trial.firstCommand=pulse.t;
     if(trial.firstCommand!==null&&pulse.applied!==trial.initialPulse)trial.delay=Math.round((pulse.t-trial.firstCommand)*1000);
    }
    if(++trial.tick===1600)trial.immediate=null;
   }
   f.t=f.fusion.t=f.gravity.t=f.control.t=api.t;
   const target=Number($('simAlt').value)+api.heightZero;
   const vertical=api.vertical.step(.005,target,$('altHold').checked,api.t<api.gustUntil?-2.8:0,api.t<api.spikeUntil?30:0,
    api.t>=api.baroOutageUntil,api.t<api.baroNoiseUntil?3:0,api.t<api.baroDelayUntil?.12:0,imuOnline,
    f.verticalInput,f.verticalBias);
   recordHeightStep(vertical);
   if(++count%8===0){
    f.vertical=vertical;f.heightZero=api.heightZero;f.magCal=timing||pwmTrialActive?M.demoMagCal:api.simMagCal;
    f.aux=M.demoSensors(f,vertical.truth);f.aux.pa=vertical.pa;
    if(vertical.pa===null)f.aux.temp=null;
    push(f);noteSensor(f.aux);
   }
  }
 }
 if(now-lastDraw>37){ui();if(api.pane==='Overview'){model(api.latest);chart();}lastDraw=now;}
 requestAnimationFrame(frame);
}
openPanel('Overview');refreshControls();requestAnimationFrame(frame);
})();
