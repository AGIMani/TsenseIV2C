import test from 'node:test';
import assert from 'node:assert/strict';
import {DetectorClient} from '../static/detector-client.js';

const hand = {handedness:[[{categoryName:"Right"}]]};
const flush = () => new Promise(resolve=>setImmediate(resolve));
for (const [scenario,gpu,cpu,labels,winner] of [
  ['fast hardware GPU',8,15,['Right'],'GPU'],
  ['slow hardware GPU',48,17,['Right'],'CPU'],
  ['no improvement',28,27,['Right'],'GPU'],
  ['candidate sees only the other hand',48,12,['Left'],'GPU'],
]) test(scenario, async()=>{
  const workers=[], probes=[];
  const client=new DetectorClient({copy:async image=>({...image,copy:true}),makeWorker:()=>{
    const delegate=workers.length?'CPU':'GPU';
    const worker={closed:false,close(){this.closed=true;},async ask(m){
      if(m.type==='init')return {delegate};
      if(m.bitmap.copy)probes.push(m.bitmap);
      return {delegate,seq:m.bitmap.seq,result:delegate==='GPU'?hand:{handedness:labels.map(categoryName=>[{categoryName}])},inference_ms:delegate==='CPU'?cpu:gpu};
    }};
    workers.push(worker);return worker;
  }});
  await client.ask({type:'init',webcam:true,expected:'Right'});
  let last;
  for(let i=0;i<40;i++){
    last=await client.ask({type:'frame',bitmap:{seq:i,close(){}}});assert.equal(last.seq,i);
    await flush();
  }
  assert.equal(last.delegate,winner);
  assert.equal(probes.length,gpu===8?0:labels[0]==='Right'?9:1);
  if(probes.length)assert.equal(probes[0].copy,true);
  assert.equal(workers.filter(w=>!w.closed).length,1);
  client.close();assert.ok(workers.every(w=>w.closed));
});
test('stopping during candidate initialization cannot revive the candidate',async()=>{
  let ready,trial;
  const live={ask:async m=>m.type==='init'?{delegate:'GPU'}:{result:hand,inference_ms:100},close(){}};
  const client=new DetectorClient({makeWorker:()=>trial||(trial=live),copy:async()=>assert.fail()});
  client.makeWorker=()=>({ask:()=>new Promise(resolve=>{ready=resolve;}),close(){}});
  await client.ask({type:'init',webcam:true,expected:'Right'});
  for(let i=0;i<21;i++)await client.ask({type:'frame'});
  client.close();ready();await flush();
  assert.equal(client.probeReady,false);assert.equal(client.trial,null);
});
