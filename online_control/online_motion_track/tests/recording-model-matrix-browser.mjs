// Production response recording -> Worker/IndexedDB -> JSONL / ZIP -> offline viewer.
// All fixtures are synthetic; no camera, glove or robot connection is opened.
import {chromium} from '@playwright/test';
import {createServer} from 'node:http';
import {readFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
const root=new URL('../../../',import.meta.url);
const channels=JSON.parse(await readFile(new URL('src/a32_driver/a32_hardware.json',root),'utf8')).channels;
const app=await readFile(new URL('../static/app.js',import.meta.url),'utf8');
const block=app.slice(app.indexOf('function applyFrameUpdate'),app.indexOf('    // Mode switches may race'))+'}';
const server=createServer(async(req,res)=>{
  if(req.url==='/'){res.setHeader('Content-Type','text/html');res.end('<!doctype html><title>Recording matrix</title>');return;}
  const name=req.url.slice(1),viewer=name==='viewer';
  if (['shared/motion-codecs.js','shared/motion-archive.js'].includes(name)) {
    res.setHeader('Content-Type','text/javascript');
    res.end(await readFile(new URL('online_control/'+name,root)));return;
  }
  if(!viewer&&!['worker-recorder.js','recording.worker.js','local-recorder.js'].includes(name)){res.writeHead(404).end();return;}
  res.setHeader('Content-Type',viewer?'text/html':'text/javascript');
  res.end(await readFile(viewer?new URL('online_control/shared/hand_control_log_viewer.html',root):new URL('../static/'+name,import.meta.url)));
});
await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
const browser=await chromium.launch({headless:true,executablePath:process.env.CHROME_PATH});
const capture=await browser.newPage(),viewer=await browser.newPage(),errors=[];
for(const page of [capture,viewer])page.on('pageerror',e=>errors.push(e.message));
const base=`http://127.0.0.1:${server.address().port}`;
try{
  await capture.goto(base);await viewer.goto(base+'/viewer');
  // Viewer is offline-capable; never request the live log catalogue in this test.
  await viewer.route('**/api/**',route=>route.fulfill({status:404,body:'test origin'}));
  let cases=0;
  for(const model of ['A3.2_v1.2'])
  for(const side of ['left','right'])for(const source of ['mediapipe','webxr','wuji_glove']){
    const maps=Object.fromEntries(['linear','rotary'].map(kind=>[kind,Object.fromEntries(channels.filter(c=>(c.unit==='mm')===(kind==='linear')).map((c,i)=>[c.joint.replace('left_hand_',side+'_hand_'),i]))]));
    const sdk={connected:true,hand_side:side,telemetry_age_ms:1,self:[],mit:[],
      telemetry_format:'a32-native-sdk-state/v2',telemetry_units:{self_current:'A',external_current:'A'}};
    for(const c of channels)sdk[c.channel][c.index]={joint:c.joint.replace('left_hand_',side+'_hand_'),online:true,valid:true,position:1,target:1.5,iq:2,iq_ref:3,temperature_centi:3500,current_unit:'A'};
    const {text,zip}=await capture.evaluate(async({model,side,source,maps,block,sdk})=>{
      const {WorkerRecorder}=await import('/worker-recorder.js');
      const r=new WorkerRecorder(e=>{throw e;});
      await r.start({model_id:model,hand_side:side,slot_maps:maps,source:'web/'+source,
        hardware_location:'local Python service / native A3 SDK',sampling:'synthetic matrix capture'});
      const points=Array.from({length:21},(_,i)=>[i/100,i/200,0]);
      const joints=Object.fromEntries(Object.values(maps).flatMap(m=>Object.keys(m).map(n=>[n,.2])));
      const actuation={model_id:model,hand_side:side,valid:true,joint_angles_rad:joints,
        linear_strokes_mm:Object.fromEntries(Object.keys(maps.linear).map(n=>[n,1.5])),
        rotary_positions_deg:Object.fromEntries(Object.keys(maps.rotary).map(n=>[n,2]))};
      const raw=source==='wuji_glove'?{tracked:true,raw_wuji:{positions_xyz:points}}:source==='webxr'
        ?{world_landmarks:[Array.from({length:25},(_,i)=>[i/100,0,0])]}:{world_landmarks:[points],normalized_landmarks:[points]};
      r.record(source+'_raw',{frame_id:7,hand_side:side,...raw});
      const apply=new Function('recorder','$','performance',block+';return applyFrameUpdate;')
        (r,id=>({value:id==='hand-model'?model:side}),performance);
      apply({frameId:7,packet:{source,session:r.id},hand:{label:side==='left'?'Left':'Right'},expected:side==='left'?'Left':'Right',timestamp_ms:0,inferredAt:0,requestStartedAt:0},
        {points,tracking:true,pose:joints,retarget_joint_angles_rad:joints,direct_joint_angles_rad:joints,mink_joint_angles_rad:joints,actuation,solve_ms:1});
      r.record('a32_sdk_sample',{hand_side:side,hardware:sdk,sent:true});
      r.record('h7',{frame_id:7,hand_side:side,source:'a32_sdk_successful_write',sent:true,joints_ui:joints,ruckig_output_joint_angles_rad:joints,sample_ticks:1,self:Array(18).fill(1.5),mit_pos:[2,2]});
      r.record('control_disarm',{hand_side:side,reason:'matrix_end'});
      await r.stop('matrix_complete',{exportFile:false});
      const file=await r.export(r.id),text=await(await fetch(file.url)).text();
      const zip=Array.from(new Uint8Array(await (await r.archive(r.id)).blob.arrayBuffer()));
      URL.revokeObjectURL(file.url);await r.remove(r.id);r.worker.terminate();return {text,zip};
    },{model,side,source,maps,block,sdk});
    const rows=text.trim().split('\n').map(JSON.parse),end=rows.at(-1);
    assert.equal(end.dropped_events,0);assert(rows.every((r,i)=>r.seq===i+1));
    assert.equal(rows[0].metadata.sampling,'synthetic matrix capture');
    assert.equal(rows[0].units.current,'per_sample');
    assert.equal(rows[0].metadata.homing_current_unit,'counts');
    assert.equal(rows[0].metadata.hardware_location,'local Python service / native A3 SDK');
    for (const [ext,mimeType,buffer] of [['.jsonl','application/x-ndjson',Buffer.from(text)],['.zip','application/zip',Buffer.from(zip)]]) {
    await viewer.locator('#file').setInputFiles({name:model+'-'+side+'-'+source+ext,mimeType,buffer});
    await viewer.waitForFunction(()=>!document.querySelector('#file').disabled);
    const loaded=await viewer.evaluate(()=>({status:document.querySelector('#status').textContent,side:document.querySelector('#handSide').value,
      rows:Object.fromEntries(['raw','mp','retarget','control','conversion','downlink','telemetry','events'].map(k=>[k,state[k].length])),
      currentUnit:motorCurrentAxisUnit(),currentValue:makeMotorSeries().current[0].points[0]?.[1],
      angleStages:Object.fromEntries(JOINT_STAGES.map(s=>[s.key,angleStages[s.key].length])),
      charts:Object.fromEntries(['joint','position','current','temperature'].map(k=>[k,document.querySelector('#'+k+'Range').textContent]))}));
    assert(!loaded.status.includes('读取失败'));assert.equal(loaded.side,side);
    assert.equal(loaded.currentUnit,'A');assert.equal(loaded.currentValue,2);
    for(const k of ['raw','mp','retarget','control','downlink','telemetry','events'])assert.equal(loaded.rows[k],1,`${model}/${side}/${source}/${k}`);
    assert.equal(loaded.rows.conversion,1);
    for(const [stage,count] of Object.entries(loaded.angleStages))assert.equal(count,1,`${model}/${side}/${source}/${stage}`);
    for(const value of Object.values(loaded.charts))assert.notEqual(value,'无数据');
    cases++;
    }
  }
  for(const filename of process.argv.slice(2)){
    const rows=(await readFile(filename,'utf8')).trim().split(/\r?\n/).map(JSON.parse);
    await viewer.locator('#file').setInputFiles(filename);
    await viewer.waitForFunction(()=>!document.querySelector('#file').disabled);
    const loaded=await viewer.evaluate(()=>({status:document.querySelector('#status').textContent,
      counts:state.counts,total:Object.values(state.counts).reduce((sum,n)=>sum+n,0),
      rows:Object.fromEntries(['retarget','conversion','downlink','telemetry','sdk','sdkEvents'].map(k=>[k,state[k].length]))}));
    assert(!loaded.status.includes('读取失败'),filename+': '+loaded.status);assert.equal(loaded.total,rows.length,filename);
    for(const k of ['retarget','conversion','downlink','telemetry'])assert.equal(loaded.rows[k],rows.filter(r=>r.type===k).length,filename+': '+k);
  }
  console.log(`PASS ${process.argv.length-2} native recorder files loaded in Chromium with matching event counts.`);
  assert.deepEqual(errors,[]);console.log(`PASS ${cases} recording/export/viewer cases: A3.2 v1.2 × 2 sides × 3 input sources × 2 formats; synthetic hardware.`);
}finally{await browser.close();await new Promise(resolve=>server.close(resolve));}
