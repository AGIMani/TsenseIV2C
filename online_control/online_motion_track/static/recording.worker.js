// Full-fidelity angle logging stays off the camera/USB/UI thread. The existing
// LocalRecorder owns IndexedDB and the JSONL schema inside this worker.
import {LocalRecorder,LOG_PART_BYTES} from './local-recorder.js';
const storage=new LocalRecorder(error=>{
  self.postMessage({event:'error',message:error.message});
},{maxBytes:Infinity,partBytes:LOG_PART_BYTES,cacheLimit:1024*1024*1024});
let accepted=0, releaseRecording;
function exclusive(fn) {
  return navigator.locks.request('tsensei-motion-cache',{ifAvailable:true},lock => {
    if (!lock) throw Error('其他页面正在使用运动缓存，请稍后再试');
    return fn();
  });
}
// Hold a single origin-wide writer lock from the size check through the final commit.
function start(metadata) {
  return new Promise((resolve,reject) => {
    exclusive(async () => {
      await storage.start(metadata);
      return new Promise(release => { releaseRecording=release; resolve(); });
    }).catch(reject);
  });
}
async function archive(id) {
  const info = (await storage.list()).find(item => item.id === id);
  if (!info) throw Error('未找到本机记录');
  await import('/shared/motion-codecs.js');
  await import('/shared/motion-archive.js');
  const blob = await self.MotionArchive.write(info,storage.archiveChunks(info),
    bytesRead => self.postMessage({event:'archive',bytesRead}));
  return {name:info.name.replace(/\.jsonl$/,'.zip'),blob,incomplete:!info.ended};
}
self.onmessage=async({data:m})=>{
  try{
    if(m.method==='record'){
      storage.record(m.type,m.data,m.t);
      if(++accepted%50===0)self.postMessage({event:'progress',accepted,bytes:storage.bytes,total:storage.previousBytes+storage.bytes});
      return;
    }
    let result;
    if(m.method==='start'){
      await start(m.args[0]);
      storage.t0=m.origin-performance.timeOrigin;
      accepted=0;
      result={id:storage.id,info:storage.info,seq:storage.seq};
    }else if(m.method==='archive'||m.method==='remove'){
      result=await exclusive(()=>m.method==='archive'?archive(m.args[0]):storage.remove(m.args[0]));
    }else if(['stop','export','list','flush','setDirectory','getDirectory'].includes(m.method)){
      if(m.method==='stop'&&m.recordingError&&!storage.error)storage.error=Error(m.recordingError);
      try { result=await storage[m.method](...m.args); }
      finally { if(m.method==='stop'){releaseRecording?.();releaseRecording=null;} }
    }else throw Error('Unknown recording operation');
    self.postMessage({request:m.request,result,accepted,bytes:storage.bytes});
  }catch(error){
    if(m.method==='record')storage.fail(error);
    else self.postMessage({request:m.request,error:error.message});
  }
};
