(function (host) {
 'use strict';
 const SERVICE='49535343-fe7d-4ae5-8fa9-9fafd205e455';
 const NOTIFY='49535343-1e4d-4bd9-ba61-23c647249616';
 const WRITE='49535343-8841-43f4-a8d4-ecbe34729bb3';
 async function open(bluetooth){
  const device=await bluetooth.requestDevice({filters:[{namePrefix:'F401-BLE'},{services:[SERVICE]}],optionalServices:[SERVICE]});
  let tx,controller,ended=false;
  const notification=event=>{if(!ended){const v=event.target.value;controller.enqueue(new Uint8Array(v.buffer,v.byteOffset,v.byteLength).slice());}};
  const stop=()=>{if(ended)return;ended=true;tx?.removeEventListener('characteristicvaluechanged',notification);device.removeEventListener('gattserverdisconnected',stop);try{controller?.close();}catch{}};
  try{
   const server=await device.gatt.connect(),service=await server.getPrimaryService(SERVICE);
   const input=await service.getCharacteristic(WRITE);tx=await service.getCharacteristic(NOTIFY);
   const readable=new ReadableStream({start(c){controller=c;},cancel(){stop();}});
   const writable=new WritableStream({async write(packet){
    if(ended||!device.gatt.connected)throw new Error('蓝牙已断开');
    // Default ATT MTU permits 20 bytes per write; keep messages stream-oriented.
    for(let i=0;i<packet.length;i+=20){
     const part=packet.subarray(i,i+20);
     if(typeof input.writeValueWithResponse==='function')await input.writeValueWithResponse(part);
     else await input.writeValue(part);
    }
   }});
   device.addEventListener('gattserverdisconnected',stop);
   tx.addEventListener('characteristicvaluechanged',notification);await tx.startNotifications();
   return {readable,writable,close(){stop();if(device.gatt.connected)device.gatt.disconnect();}};
  }catch(err){stop();if(device.gatt.connected)device.gatt.disconnect();throw err;}
 }
 const lib={open,SERVICE,NOTIFY,WRITE};
 if(typeof module==='object')module.exports=lib;else host.BenchBLE=lib;
})(globalThis);
