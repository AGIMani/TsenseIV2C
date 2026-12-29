// Shared by the recording worker and the offline viewer. One ordered batch in
// memory at a time. original_record is authoritative, including unknown fields.
(() => {
  const C = globalThis.MotionCodecs;
  const format = 'tsensei-motion/v1', MiB = 1024 ** 2;
  const encoder = new TextEncoder(), decoder = new TextDecoder('utf-8', {fatal:true});
  const options = {useWebWorkers:false, level:0};
  function table(row) {
    if (row.type === 'joint_angles') return 'joint_angles';
    if (row.type.endsWith('_raw')) return 'raw_data';
    if (row.self_collision || row.type.includes('collision')) return 'collision';
    if (row.landmarks) return 'landmarks';
    if (['conversion','a32_conversion','h7','downlink','control_target','planner_sample'].includes(row.type)) return 'motor_commands';
    if (['telemetry','board_telemetry','a32_sdk_sample'].includes(row.type)) return 'telemetry';
    if (row.type === 'retarget' || row.type.includes('timing')) return 'performance';
    return 'events';
  }
  function columns(name, records) {
    const cols = [];
    function add(key, type, get) {
      const data = records.map(r => get(r) ?? null);
      if (data.some(x => x !== null)) cols.push({name:key,type,data});
    }
    const numeric = (key,get) => add(key,'DOUBLE',r => {
      const n = get(r.row);
      return Number.isFinite(n) ? n : null;
    });
    add('row_index','INT32', r => r.index);
    for (const key of ['type','stage','hand_side','source','model_id']) add(key,'STRING',r => typeof r.row[key] === 'string' ? r.row[key] : null);
    for (const key of ['seq','t','frame_id','tick','sample_ticks','sent_at_unix_ms','solve_ms','infer_ms','control_dt_s']) numeric(key,r => r[key]);
    add('sent','BOOLEAN', r => typeof r.row.sent === 'boolean' ? r.row.sent : null);
    if (name === 'joint_angles') {
      const keys = new Set();
      for (const {row} of records) for (const key of Object.keys(row.joints || {})) keys.add(key);
      for (const key of keys) numeric('joint.' + key, r => r.joints?.[key]);
    }
    if (name === 'landmarks') {
      for (let i=0;i<21;i++) for (const [j,axis] of ['x','y','z'].entries())
        numeric('p'+i+'_'+axis, r => r.landmarks?.[i]?.[j] ?? r.landmarks?.[i]?.[axis]);
    }
    if (name === 'collision') {
      for (const key of ['min_distance_mm','correction_deg','raw_min_distance_mm','solve_ms'])
        numeric('collision_'+key, r => r.self_collision?.[key]);
    }
    if (name === 'motor_commands') {
      for (const key of ['linear_mm','rotary_deg','self','mit_pos']) {
        for (let i=0;i<20;i++) numeric(key+'_'+i, r => r[key]?.[i]);
      }
    }
    add('original_record','STRING',r => r.line);
    return cols;
  }
  async function rows(file, columns) {
    return C.parquetReadObjects({file, columns, compressors:{ZSTD:C.decompress}});
  }
  async function write(info, chunks, progress = () => {}) {
    await C.ready;
    const zip = new C.ZipWriter(new C.BlobWriter('application/zip'), options);
    const manifest = {format, session:info.header && JSON.parse(info.header),
      recording_status:{ended:!!info.ended,error:info.error}, rows:0, bytes:0, batches:[]};
    const groups = new Map();
    let size = 0, count = 0;
    async function flush() {
      if (!count) return;
      const batch = [];
      for (const [name,records] of groups) {
        const path = 'part-' + String(manifest.batches.length+1).padStart(4,'0') + '/' + name + '.parquet';
        const file = C.parquetWriteBuffer({columnData:columns(name,records), codec:'ZSTD',
          compressors:{ZSTD:b => C.compress(b,3)}, statistics:false,
          kvMetadata:[{key:'motion_session',value:info.header || ''}]});
        const check = await rows(file,['row_index','original_record']);
        if (check.length !== records.length || check.some((r,i) =>
          r.row_index !== records[i].index || r.original_record !== records[i].line)) throw Error('Parquet 数据校验失败');
        await zip.add(path,new C.Uint8ArrayReader(new Uint8Array(file)),options);
        batch.push({path,rows:records.length});
      }
      manifest.batches.push(batch);
      groups.clear();
      progress(manifest.bytes);
      count = size = 0;
    }
    for await (const chunk of chunks) {
      for (const line of chunk.split('\n')) {
        if (!line) continue;
        const row = JSON.parse(line), name = table(row);
        if (row.type === 'session_end') manifest.session_end = row;
        if (!manifest.session && row.type === 'session') manifest.session = row;
        if (!groups.has(name)) groups.set(name,[]);
        groups.get(name).push({row,line,index:manifest.rows++});
        const bytes = encoder.encode(line).length + 1;
        size += bytes;
        manifest.bytes += bytes;
        if (++count >= 8192 || size >= 8*MiB) await flush();
      }
    }
    await flush();
    if (!manifest.rows || (info.bytes && info.bytes !== manifest.bytes)) throw Error('缓存不完整，无法校验记录长度');
    await zip.add('metadata.json',new C.Uint8ArrayReader(encoder.encode(JSON.stringify(manifest))),options);
    return zip.close();
  }
  async function read(file, consume, anglesOnly = false) {
    await C.ready;
    let count = 0;
    function emit(row) { consume(row); count++; }
    async function decode(buffer, projected) {
      const meta = C.parquetMetadata(buffer);
      const names = meta.schema.slice(1).map(s => s.name);
      if (meta.num_rows > 1000000 || !names.includes('original_record')) throw Error('不支持的运动记录结构');
      if (projected && names.some(k => k.startsWith('joint.'))) {
        const keys = names.filter(k => k.startsWith('joint.'));
        const records = await rows(buffer,names.filter(k => k !== 'original_record'));
        return records.map(r => ({index:r.row_index,row:{type:r.type,t:r.t,seq:r.seq,stage:r.stage,frame_id:r.frame_id,hand_side:r.hand_side,model_id:r.model_id,sent:r.sent,joints:Object.fromEntries(keys.filter(k => r[k] != null).map(k => [k.slice(6),r[k]]))}}));
      }
      return (await rows(buffer,['row_index','original_record'])).map(r => ({index:r.row_index,row:JSON.parse(r.original_record)}));
    }
    if (/\.parquet$/i.test(file.name)) {
      if (file.size > 128*MiB) throw Error('单个 Parquet 文件过大');
      const buffer = await file.arrayBuffer();
      const header = C.parquetMetadata(buffer).key_value_metadata?.find(k => k.key === 'motion_session')?.value;
      const data = await decode(buffer,anglesOnly);
      if (header && data[0]?.row.type !== 'session') consume(JSON.parse(header));
      for (const {row} of data) emit(row);
      return count;
    }
    const zip = new C.ZipReader(new C.BlobReader(file),options);
    try {
      const entries = new Map();
      for (const e of await zip.getEntries()) {
        if (entries.has(e.filename)) throw Error('压缩包内文件重名');
        if (!e.directory) entries.set(e.filename,e);
      }
      async function extract(path) {
        const e = entries.get(path);
        if (!e || e.uncompressedSize > 128*MiB || e.compressionMethod !== 0) throw Error('运动记录分段缺失或格式错误');
        entries.delete(path);
        return e.getData(new C.Uint8ArrayWriter(),{...options,checkSignature:true});
      }
      const meta = JSON.parse(decoder.decode(await extract('metadata.json')));
      if (meta.format !== format || !Array.isArray(meta.batches)) throw Error('不支持的运动记录版本');
      if (anglesOnly && meta.session) consume({...meta.session,recording_status:meta.recording_status});
      for (const batch of meta.batches) {
        const records = [];
        for (const part of batch) {
          if (anglesOnly && !part.path.endsWith('/joint_angles.parquet')) continue;
          const data = await decode((await extract(part.path)).buffer, anglesOnly);
          if (part.rows !== data.length) throw Error('分段行数校验失败');
          for (const row of data) records.push(row);
        }
        records.sort((a,b) => a.index-b.index);
        for (const {index,row} of records) {
          if (!anglesOnly && index !== count) throw Error('运动记录顺序校验失败');
          if (row.type === "session" && !meta.recording_status?.ended) row.recording_status = meta.recording_status;
          emit(row);
        }
      }
      if (anglesOnly && meta.session_end) consume(meta.session_end);
      if (!anglesOnly && (count !== meta.rows || entries.size)) throw Error('运动记录清单校验失败');
      return count;
    } finally { await zip.close(); }
  }
  globalThis.MotionArchive = {write,read};
})();
