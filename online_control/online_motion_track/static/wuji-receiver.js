import {WebXRReceiver} from './webxr-receiver.js';

export class WujiReceiver extends WebXRReceiver {
  constructor(options) {
    let sequence=0;
    const combined=options.combined===true;
    super({...options, endpoint:combined?'/api/wuji/frame':'/api/wuji/latest', source:'wuji_glove',
      pollMs:combined&&!options.background?8:16, fixedCadence:true,
      requestData:began=>combined&&!options.background?{sequence:sequence++,timestamp_ms:began,capture_unix_ms:Date.now()}: {},
      onFrame:snapshot=>options.onFrame({...snapshot,combined_frame:combined})});
  }
}

export function wujiStatus(snapshot) {
  const meta=snapshot.source_metadata||{}, glove=snapshot.glove_status;
  if(snapshot.connection_error||meta.event==='transport_error')return '手套采集服务连接中断，正在重试';
  if(glove?.connected){
    if(glove.error)return `手套已连接 · ${glove.error}`;
    if(glove.age_ms==null)return '手套已连接 · 等待首帧';
    if(glove.age_ms>=350)return '手套已连接 · 骨架已过期';
    return `手套已连接 · 数据龄期 ${Math.round(glove.age_ms)} ms`;
  }
  if(glove?.sides?.length)return '已连接另一侧手套，请检查左右手选择';
  if(glove?.error)return `连接异常 · ${glove.error}`;
  if(glove)return glove.state==='connecting'?'正在连接手套':'正在搜索手套';
  if(snapshot.hand)return `手套已连接 · 数据龄期 ${Math.round(snapshot.age_ms)} ms`;
  if(meta.event==='processing_error')return '连接状态未知';
  if(meta.error)return `等待手套 · ${meta.error}`;
  if(Number.isFinite(snapshot.age_ms)&&snapshot.age_ms>=350)return '手套骨架已过期，等待新数据';
  return '等待所选手套，请检查电源、网络与左右手选择';
}

export function wujiSolverStatus(snapshot){
  const solver=snapshot.solver_status, meta=snapshot.source_metadata||{};
  if(snapshot.connection_error)return '等待采集服务恢复';
  if(solver?.state==='error'||meta.event==='processing_error')
    return solver?.message||meta.error||'求解失败，请重新开始识别';
  if(solver?.state==='paused')return solver.message||'求解暂停';
  if(snapshot.glove_status&&(!snapshot.glove_status.connected||snapshot.glove_status.age_ms==null||
      snapshot.glove_status.age_ms>=350))return '等待有效骨架';
  if(snapshot.hand&&(snapshot.tracking||snapshot.update?.tracking))return '正在跟随';
  if(solver?.state==='tracking'&&!snapshot.hand)return '求解正常 · 预览帧已过期';
  if(snapshot.hand||snapshot.glove_status?.connected)return '正在求解';
  return '等待有效骨架';
}
