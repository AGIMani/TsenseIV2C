import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import '../../shared/motion-codecs.js';
import '../../shared/motion-archive.js';

const app=readFileSync(new URL('../static/app.js',import.meta.url),'utf8');
test('stop only seals the cache, manual downloads use the archive worker',()=>{
  const stop=app.slice(app.indexOf('async function stop('),app.indexOf('function schedule('));
  assert.match(stop,/recorder.stop\(message,\{exportFile:false\}\)/);
  assert.doesNotMatch(stop,/\.click\(|archive\(|downloadMotion\(/);
  assert.match(app,/await recorder.archive\(item.id\)/);
});

test('Parquet + Zstd preserves every cached event and original order across batches',async()=>{
  const session={type:'session',metadata:{model_id:'A3.2_v1.2',hand_name:'样机 🌐'}};
  const events=[session,{type:'unknown',t:2,nested:{row_index:7,raw:[null,1.123456789012345,false]}},
    {type:'control_target',self_collision:{min_distance_mm:-1.2}},
    {type:'manus_glove',landmarks:[[1,2,3]]},
    {type:'a32_sdk_sample',hardware:{self:[{iq:1.23}]}},
    {type:'h7',self:[0,4.56],sent:false,error:'失败'},
    ...Array.from({length:8200},(_,i)=>({type:'joint_angles',frame_id:i,t:3-i/500,stage:['retarget','mink','ruckig','direct','sdk'][i%5],
      sent:true,joints:{left_hand_index_PIP_joint:Math.sin(i)}})),
    {type:'session_end',dropped_events:0}];
  const text=events.map(e=>JSON.stringify(e)+'\n').join('');
  const info={header:JSON.stringify(session),bytes:Buffer.byteLength(text),ended:true};
  const zip=await MotionArchive.write(info,[text]);
  const restored=[];
  assert.equal(await MotionArchive.read(zip,r=>restored.push(r)),events.length);
  assert.deepEqual(restored,events);
  const angles=[];
  assert.equal(await MotionArchive.read(zip,r=>angles.push(r),true),8200);
  assert.deepEqual(angles.slice(1,-1).map(r=>r.joints),events.filter(r=>r.joints).map(r=>r.joints));
  assert.equal(angles[5].stage,'sdk');
  const reader=new MotionCodecs.ZipReader(new MotionCodecs.BlobReader(zip));
  const entries=await reader.getEntries();
  const part=entries.find(e=>e.filename.endsWith('joint_angles.parquet'));
  const file=await part.getData(new MotionCodecs.BlobWriter());
  file.name='joint_angles.parquet';
  const metadata=MotionCodecs.parquetMetadata(await file.arrayBuffer());
  assert(metadata.row_groups.every(g=>g.columns.every(c=>c.meta_data.codec==='ZSTD')));
  const standalone=[];
  await MotionArchive.read(file,r=>standalone.push(r));
  assert.deepEqual(standalone[0],session);
  assert.deepEqual(standalone[1],events[6]);
  await reader.close();
  await assert.rejects(MotionArchive.read(zip.slice(0,zip.size-80),()=>{}));
  await assert.rejects(MotionArchive.write({...info,bytes:100},[info.header+'\n']),/缓存不完整/);
});
