// Exercise the actual frame handler with fake camera/worker interfaces. No
// camera, USB, live server or browser session is opened by these unit tests.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {LatestFrameQueue} from '../static/latest-frame-queue.js';

const app=readFileSync(new URL('../static/app.js',import.meta.url),'utf8');
const source=app.slice(app.indexOf('async function processFrame('),app.indexOf('function applyFrameUpdate'));
const deferred=()=>{let resolve;const promise=new Promise(r=>resolve=r);return {resolve,promise};};
const flush=()=>new Promise(resolve=>setImmediate(resolve));
function setup({inputFiltering=true, overlaySmoothing=true}={}){
  const inference=deferred(),events=[],packets=[],records=[],overlays=[];
  const bitmap={closed:0,close(){this.closed++;}};
  const video={readyState:2,currentTime:1,videoWidth:640,videoHeight:480};
  const context={active:true,generation:1,lastVideoTime:-1,sequence:0,performance:{now:()=>100},Date,
    isLeapCamera:()=>true,leapCamera:{read:async()=>bitmap,recordInference(){},
      meta:{source:'leapmotion_camera',width:640,height:480,age_ms:0,stale_after_ms:350}},leapCameraStatus:()=> 'camera status',
    $:id=>id==='video'?video:{value:'left',parentElement:{classList:{toggle(){}}},checked:id==='mediapipe-filter'?inputFiltering:overlaySmoothing},createImageBitmap:async()=>bitmap,
    client:{ask:()=>{events.push('infer');return inference.promise;}},
    overlay:{setHands:(...args)=>{overlays.push(args);events.push('overlay');},clear:()=>events.push('clear')},schedule:()=>events.push('schedule'),
    recorder:{record:(type,data)=>records.push({type,data})},session:{session:'unit-session'},
    localControl:{observeHand:()=>events.push('hand')},isControlModel:()=>true,isV2:()=>false,isA32:()=>false,
    framePipeline:{offer:frame=>{packets.push(frame);events.push('offer');}},
    stop:async()=>{events.push('stop');context.generation++;context.active=false;},
    notice:message=>events.push(message),cameraError:error=>error.message,
  };
  const process=vm.runInNewContext(source+';processFrame;',context);
  const points=Array.from({length:21},(_,i)=>({x:i*.001,y:.02,z:.03}));
  const detection={inference_ms:16,result:{worldLandmarks:[points],landmarks:[points],
    handedness:[[{categoryName:'Left',score:.95}]]}};
  return {process,context,inference,events,packets,records,overlays,bitmap,detection};
}

test('registers next camera frame after inference, without waiting on retarget', async()=>{
  const h=setup(),pending=h.process(1);
  await flush();assert.deepEqual(h.events,['infer']);
  h.inference.resolve(h.detection);await pending;
  assert.deepEqual(h.events,['infer','schedule','offer','overlay']);
  assert.equal(h.packets[0].packet.session,'unit-session');
  assert.equal(h.packets[0].packet.hand.world.length,21);
  assert.equal(h.packets[0].packet.hand.world,h.records[0].data.world_landmarks[0]);
  assert.equal(h.packets[0].packet.hand.normalized,h.records[0].data.normalized_landmarks[0]);
  assert.equal(h.overlays[0][0],h.detection.result.landmarks);
  assert.equal(h.overlays[0][2].timestampMs,h.packets[0].packet.timestamp_ms);
  assert.deepEqual([...h.overlays[0][2].labels],['Left']);
});

for (const inputFiltering of [false, true]) for (const overlaySmoothing of [false, true]) {
  test(`input filter=${inputFiltering}, overlay=${overlaySmoothing}: raw packet and choices stay independent`, async () => {
    const h=setup({inputFiltering,overlaySmoothing}), pending=h.process(1);
    await flush(); h.inference.resolve(h.detection); await pending;
    assert.equal(h.packets[0].packet.mediapipe_filter_enabled,inputFiltering);
    assert.equal(h.records[0].data.mediapipe_filter_enabled,inputFiltering);
    assert.equal(h.records[0].data.overlay_smoothing_enabled,overlaySmoothing);
    assert.equal(h.packets[0].packet.hand.world,h.records[0].data.world_landmarks[0]);
    assert.equal(h.overlays[0][0],h.detection.result.landmarks);
  });
}

test('stop or model change during inference cannot submit a late target', async()=>{
  const h=setup(),pending=h.process(1);await flush();
  h.context.generation=2;h.context.active=false;
  h.inference.resolve(h.detection);await pending;
  assert.equal(h.packets.length,0);assert.deepEqual(h.events,['infer']);
});

test('stop during bitmap creation releases the image and never invokes inference', async()=>{
  const h=setup(),image=deferred();h.context.leapCamera.read=()=>image.promise;
  const pending=h.process(1);h.context.generation=2;image.resolve(h.bitmap);await pending;
  assert.equal(h.bitmap.closed,1);assert.deepEqual(h.events,[]);assert.equal(h.packets.length,0);
});

test('no-hand frames still reach the queue to end tracking', async()=>{
  const h=setup(),pending=h.process(1);await flush();
  h.inference.resolve({result:{},inference_ms:16});await pending;
  assert.equal(h.packets[0].packet.hand,null);
});

test('slow GPU inference updates both overlay and backend without renewing capture time', async()=>{
  const h=setup(),sent=[],returned=[];
  h.context.api=async(path,packet)=>{sent.push({path,packet});return {tracking:true};};
  const submit=vm.runInNewContext(app.slice(app.indexOf('function submitQueuedFrame'),app.indexOf('function applyFrameUpdate'))+';submitQueuedFrame;',h.context);
  h.context.framePipeline=new LatestFrameQueue({now:()=>h.context.performance.now(),
    process:submit,onResult:frame=>returned.push(frame),onError:error=>{throw error;}});
  const pending=h.process(1);await flush();
  h.context.performance.now=()=>234;h.inference.resolve({...h.detection,inference_ms:134});
  await pending;await flush();
  assert.equal(h.overlays.length,1);assert.equal(returned.length,1);
  assert.equal(sent[0].path,'/api/frame');
  assert.equal(sent[0].packet.timestamp_ms,100);
  assert.equal(sent[0].packet.source_age_ms,134);
  assert.equal(h.records[0].data.timestamp_ms,100);
  assert.equal(sent[0].packet.capture_unix_ms,returned[0].packet.capture_unix_ms);
  assert.equal(returned[0].packet.source_age_ms,undefined);
  assert.equal(h.context.framePipeline.stats.expired,0);
});

test('new camera pipeline requires the H7 freshness capability from a hardware server',async()=>{
  const h=setup(),sent=[];
  h.context.api=async(...args)=>sent.push(args);
  h.context.session.hardware={armed:false};
  const submit=vm.runInNewContext(app.slice(app.indexOf('function submitQueuedFrame'),app.indexOf('function applyFrameUpdate'))+';submitQueuedFrame;',h.context);
  const frame={packet:{timestamp_ms:0,capture_unix_ms:123456}};
  assert.throws(()=>submit(frame),/重启本机手势服务/);
  assert.equal(sent.length,0);
  h.context.session.camera_freshness_limit_ms=400;
  await submit(frame);
  assert.equal(sent[0][1].capture_unix_ms,123456);
  assert.equal(sent[0][1].source_age_ms,100);
});

test('A3.2 sends raw detection and capture time to the server recorder', async()=>{
  const h=setup();h.context.isA32=()=>true;h.context.isControlModel=()=>false;
  h.detection.result.worldLandmarks.push(h.detection.result.worldLandmarks[0]);
  h.detection.result.landmarks.push(h.detection.result.landmarks[0]);
  h.detection.result.handedness.push([{categoryName:'Right',score:.9}]);
  const pending=h.process(1);await flush();h.inference.resolve(h.detection);await pending;
  const packet=h.packets[0].packet;
  assert.equal(packet.raw_detection.world.length,2);
  assert.equal(packet.raw_detection.normalized.length,2);
  assert.equal(packet.raw_detection.labels[1].label,'Right');
  assert.equal(packet.raw_detection.world,h.records[0].data.world_landmarks);
  assert(packet.capture_unix_ms>0);
});

test('a slow inference consumes only the latest presentation, even if video.currentTime changes',async()=>{
  const {CameraFrames}=await import('../static/camera-stream.js');
  let next, cancelled=0;
  const video={readyState:2,currentTime:1,requestVideoFrameCallback:fn=>{next=fn;return 9;},
    cancelVideoFrameCallback:id=>{cancelled=id;}};
  const stream=new CameraFrames(video), seen=[];
  stream.next(frame=>seen.push(frame));
  next(100,{presentedFrames:1,presentationTime:95});
  next(120,{presentedFrames:2,captureTime:110});
  next(140,{presentedFrames:3,captureTime:130});
  stream.next(frame=>seen.push(frame));
  stream.next(frame=>seen.push(frame));
  video.currentTime+=.001;next(141,{presentedFrames:3,captureTime:130});
  assert.deepEqual(seen,[{time:95,clock:'presentation'},{time:130,clock:'capture'}]);
  stream.close();next(160,{presentedFrames:4,presentationTime:155});
  assert.equal(cancelled,9);assert.equal(seen.length,2);
});

function cameraSetup() {
  const h=setup();
  const elements=new Map();
  h.context.$=id=>{
    if(!elements.has(id))elements.set(id,{value:'left',parentElement:{classList:{toggle(){}}}});
    return elements.get(id);
  };
  h.context.isLeapCamera=()=>true;
  h.context.leapCamera={read:async()=>h.bitmap,recordInference(){},inferenceFps:60,
    meta:{source:'leapmotion_camera',width:512,height:512,age_ms:8,stale_after_ms:350}};
  return h;
}

test('Leap IR feeds MediaPipe image points and preserves camera provenance',async()=>{
  const h=cameraSetup(),pending=h.process(1);await flush();
  h.inference.resolve(h.detection);await pending;
  assert.equal(h.packets[0].packet.source,'mediapipe');
  assert.deepEqual([...h.packets[0].packet.camera_size],[512,512]);
  assert.equal(h.packets[0].packet.source_metadata.camera.source,'leapmotion_camera');
  assert.equal(h.packets[0].hand.world.length,21);
});

test('camera loss and an image expiring during inference both clear the hand',async()=>{
  for(const lost of [true,false]) {
    const h=cameraSetup();
    if(lost)h.context.leapCamera.read=async()=>null;
    const pending=h.process(1);await flush();
    if(!lost){h.context.performance.now=()=>500;h.inference.resolve(h.detection);}
    await pending;
    assert.equal(h.packets[0].packet.hand,null);
    if(lost)assert.ok(!h.events.includes('infer'));
  }
});

test('Leap IR scheduling is independent of display refresh and video readiness',()=>{
  const source=app.slice(app.indexOf('function schedule(token)'),app.indexOf('async function processFrame('));
  const callbacks=[];
  const context={active:true,generation:1,isLeapCamera:()=>true,leapCamera:{},frameCallback:null,
    queueMicrotask:fn=>callbacks.push(fn),processFrame:()=>{},$:()=>{throw Error('webcam should not be queried');}};
  vm.runInNewContext(source+';schedule(1);',context);
  assert.equal(callbacks.length,1);
});
