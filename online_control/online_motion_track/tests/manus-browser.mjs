// Simulated Manus SDK -> real relay/A3.2 solver process -> browser UI.
// Both device transports are simulated; no hardware is connected or moved.
import {chromium} from '@playwright/test';
import {spawn} from 'node:child_process';
import {mkdir} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
import assert from 'node:assert/strict';

const root=fileURLToPath(new URL('../../../',import.meta.url));
const fixture=spawn(process.env.HAND_PYTHON||'python', ['-u','tests/run_manus_browser_fixture.py'],
  {cwd:root,stdio:['pipe','pipe','pipe']});
const url=await new Promise((resolve,reject)=>{
  let text='';const deadline=setTimeout(()=>{fixture.kill();reject(Error('Manus fixture timed out'));},30000);
  fixture.stdout.on('data',chunk=>{text+=chunk;const match=text.match(/MANUS_TEST_URL=(http:\/\/\S+)/);
    if(match){clearTimeout(deadline);resolve(match[1]);}});
  fixture.stderr.on('data',chunk=>process.stderr.write(chunk));
  fixture.once('exit',code=>{clearTimeout(deadline);reject(Error(`Manus fixture exited ${code}: ${text}`));});
});
const browser=await chromium.launch({headless:true,...(process.env.CHROME_PATH?{executablePath:process.env.CHROME_PATH}:{}),
  args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
const page=await browser.newPage({viewport:{width:1100,height:850}});
page.setDefaultTimeout(30000);
const errors=[],results=[],calibrationRequests=[],controlActions=[];
let legacyTrackingFrames=0,calibrating=false;
page.on('pageerror',error=>errors.push(error.message));
page.on('request',request=>{
  if(request.url().endsWith('/api/frame')) {
    if(calibrating)calibrationRequests.push(request.postDataJSON());else legacyTrackingFrames++;
  }
  if(/\/api\/(a32|a30|v2)\/control$/.test(request.url()))controlActions.push(request.postDataJSON()?.action);
});
page.on('response',async response=>{
  if(response.url().endsWith('/api/manus/frame')&&response.ok()) {
    const snapshot=await response.json().catch(()=>null);if(snapshot?.update)results.push(snapshot);
  }
});
await page.addInitScript(()=>{
  window.cameraRequests=0;
  navigator.mediaDevices.getUserMedia=()=>{window.cameraRequests++;throw Error('Manus must not request the camera');};
});
const running=()=>page.waitForFunction(()=>document.querySelector('#tracking-dot').classList.contains('online'));
const ready=()=>page.waitForFunction(()=>!document.querySelector('#start').disabled);
async function stop() {
  await page.locator('#start').click();await page.waitForFunction(()=>!document.querySelector('#input-source').disabled);
}
try {
  await page.goto(url+'/?source=manus');
  await ready();
  for (const source of ['native_mediapipe','webxr','wuji_glove','leapmotion','manus_glove','leapmotion_camera']) {
    assert.equal(await page.locator(`#input-source option[value="${source}"]`).count(),1);
  }
  assert.equal(await page.locator('#input-source').inputValue(),'manus_glove');
  assert(await page.locator('#manus-input-panel').isVisible());
  assert(!(await page.locator('#native-camera-control').isVisible()));
  assert.match(await page.locator('#manus-input-panel').textContent(),/Manus/);
  assert(await page.locator('#a32-sdk-panel').isVisible());
  await page.locator('#collision-mode').selectOption('off');
  if(await page.locator('#recording').isChecked())await page.locator('label').filter({has:page.locator('#recording')}).click();
  await page.locator('#start').click();await running();
  await page.locator('#raw-glove-stage canvas').waitFor({state:'visible'});
  assert.equal(await page.locator('#camera-caption').textContent(), 'MANUS / RAW · 21 POINTS');
  assert.match(await page.locator('#skeleton-status').textContent(),/Manus.*21 点/);
  assert(results.some(s=>s.update.source==='manus_glove'&&s.update.tracking));
  const pinch = page.locator('#pinch-enabled');
  const initialPinch = await pinch.isChecked();
  for (const enabled of [!initialPinch, initialPinch]) {
    const next = page.waitForResponse(async response => {
      if (!response.url().endsWith('/api/manus/frame') || !response.ok()) return false;
      const {update} = await response.json();
      return update?.tracking && update.pinch_enabled === enabled;
    });
    await page.locator('label:has(#pinch-enabled)').click();
    const frame = await (await next).json();
    assert.deepEqual(frame.hand.world, results.find(s=>s.update.tracking).hand.world);
    assert.equal(await pinch.isChecked(), enabled);
  }
  assert.equal(await page.evaluate(()=>window.cameraRequests),0);
  await mkdir(root+'.work/manus',{recursive:true});
  await page.screenshot({path:root+'.work/manus/left.png',fullPage:true});
  console.log('MANUS_UI left tracking');

  fixture.stdin.write('pause\n');
  await page.waitForFunction(()=>/数据龄期 (?:[5-9]\d{2}|\d{4,}) ms/.test(document.querySelector('#manus-state').textContent));
  assert(await page.locator('#tracking-dot.online').count());
  const retained = results.filter(s=>s.age_ms>=250 && s.update.tracking);
  assert(retained.length>=2);
  assert.equal(retained.at(-1).raw_manus.sequence,retained.at(-2).raw_manus.sequence);
  assert.notEqual(retained.at(-1).update.sequence,retained.at(-2).update.sequence);
  assert(await page.locator('#raw-glove-stage').isVisible());
  assert(await page.locator('#camera-placeholder').isHidden());
  fixture.stdin.write('resume\n');await running();
  await page.route('**/api/manus/frame',route=>route.abort());
  await page.waitForFunction(()=>document.querySelector('#manus-state').textContent.includes('正在重试'));
  await page.waitForFunction(()=>!document.querySelector('#tracking-dot').classList.contains('online'));
  await page.unroute('**/api/manus/frame');await running();
  console.log('MANUS_UI repeated input/network recovery');

  await stop();assert.equal(await page.locator('#manus-state').textContent(),'已停止');
  await page.locator('#side').selectOption('right');await ready();
  const downloads=[];
  page.on('download',file=>downloads.push(file));
  await page.locator('label').filter({has:page.locator('#recording')}).click();
  assert(await page.locator('#recording').isChecked());
  await page.locator('#start').click();await running();
  assert(await page.locator('#download-local').isDisabled());
  assert.match(await page.locator('#tracking-text').textContent(),/右手已识别/);
  await page.screenshot({path:root+'.work/manus/right.png',fullPage:true});
  await stop();await ready();
  assert.equal(downloads.length,0,'stop must not download automatically');
  const pending=page.waitForEvent('download');
  await page.locator('#download-local').click();
  const archive=await pending;
  assert.match(archive.suggestedFilename(),/\.zip$/);
  assert.equal(await archive.failure(),null);
  await page.reload();await ready();
  await page.locator('#motion-open').click();
  await page.locator('#motion-history').waitFor({state:'visible'});
  assert.equal(await page.locator('#motion-list strong').count(),1,'download must retain the cached recording');
  const restored=page.waitForEvent('download');
  await page.locator('#motion-list button').first().click();
  assert.equal((await restored).suggestedFilename(),archive.suggestedFilename());
  await page.evaluate(async()=>{
    const {WorkerRecorder}=await import('/worker-recorder.js');
    const r=new WorkerRecorder();
    for(const hand_name of ['batch A','batch B']){
      await r.start({hand_name,model_id:'A3.2_v1.2'});
      r.record('test',{hand_name});
      await r.stop();
    }
    r.worker.terminate();
  });
  await page.locator('#motion-open').click();
  await page.locator('#motion-history').waitFor({state:'visible'});
  const boxes=page.locator('#motion-list input'),all=page.locator('#motion-select-all');
  assert.equal(await boxes.count(),3);
  assert(await page.locator('#motion-remove').isDisabled());
  await all.check();
  assert.equal(await page.locator('#motion-list input:checked').count(),3);
  await boxes.last().uncheck();
  assert(await all.evaluate(el=>el.indeterminate));
  await page.locator('#motion-remove').click();
  assert.match(await page.locator('#motion-confirm-info').innerText(),/2 条记录/);
  await page.locator('#motion-cancel').click();
  assert.equal(await boxes.count(),3);
  await page.locator('#motion-remove').click();
  await page.locator('#motion-accept').click();
  await page.waitForFunction(()=>document.querySelectorAll('#motion-list strong').length===1);
  assert.doesNotMatch(await page.locator('#motion-list strong').innerText(),/batch/);
  assert.match(await page.locator('#motion-list small').innerText(),/manus/);
  assert(await page.locator('#motion-remove').isDisabled());
  await page.locator('#motion-list button').last().click();
  await page.locator('#motion-accept').click();
  await page.waitForFunction(()=>!document.querySelector('#motion-list strong'));
  await page.keyboard.press('Escape');
  console.log('MANUS_UI manual ZIP, reload, download again and explicit removal');
  await page.locator('#input-source').selectOption('native_mediapipe');
  assert(await page.locator('#native-camera-control').isVisible());assert(!(await page.locator('#manus-input-panel').isVisible()));
  await page.locator('#input-source').selectOption('manus_glove');
  assert.match(await page.locator('#calibration-link').getAttribute('href'),/source=manus/);
  assert.equal(legacyTrackingFrames,0,'tracking must consume server solves without reuploading skeletons');
  console.log('MANUS_UI right/stop/source switch');

  calibrating=true;
  await page.goto(url+'/calibration?source=manus');await ready();
  assert.equal(await page.locator('#input-source').inputValue(),'manus_glove');
  assert(!(await page.locator('#native-camera-control').isVisible()));
  assert.match(await page.locator('#source-help').textContent(),/Manus/);
  await page.locator('#start').click();
  await page.waitForFunction(()=>document.querySelector('#solve-status').textContent.includes('实时求解'));
  assert(calibrationRequests.some(p=>p.source==='manus_glove'&&p.manus_revision>=0&&Number.isFinite(p.source_epoch)));
  assert.equal(await page.evaluate(()=>window.cameraRequests),0);
  await page.locator('#start').click();
  await page.waitForFunction(()=>document.querySelector('#start').textContent==='接入实时输入');
  assert.equal(await page.locator('#input-x').isDisabled(),false);
  console.log('MANUS_UI calibration latest/revision/freeze');

  await mkdir(root+'.work/manus',{recursive:true});
  await page.screenshot({path:root+'.work/manus/calibration.png',fullPage:true});
  assert.deepEqual(errors,[]);
  assert(!controlActions.some(action=>['arm','connect','enable'].includes(action)),'input must not activate robot hardware');
  console.log(JSON.stringify({passed:true,solvedFrames:results.length,calibrationFrames:calibrationRequests.length,
    scope:'synthetic trusted Manus observations with real solver and UI; no native SDK/device validation',errors}));
} catch(error) {
  console.error('MANUS_UI_FAILURE',JSON.stringify({message:error.message,errors,
    notice:await page.locator('#notice').textContent().catch(()=>null),
    input:await page.locator(calibrating?'#input-status':'#manus-state').textContent().catch(()=>null)}));
  await mkdir(root+'.work/manus',{recursive:true});
  await page.screenshot({path:root+'.work/manus/failure.png',fullPage:true}).catch(()=>{});
  throw error;
} finally {
  await browser.close();fixture.stdin.end('quit\n');
  await new Promise(resolve=>{const timer=setTimeout(()=>{fixture.kill();resolve();},6000);
    fixture.once('exit',()=>{clearTimeout(timer);resolve();});});
}
