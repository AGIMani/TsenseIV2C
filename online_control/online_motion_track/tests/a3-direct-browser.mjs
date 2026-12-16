// Production UI/session lifecycle with synthetic API responses and a lightweight
// renderer. No camera, glove, serial device or native SDK is opened.
import {chromium} from '@playwright/test';
import {createServer} from 'node:http';
import {readFile} from 'node:fs/promises';
import assert from 'node:assert/strict';

const models=['A3.2_v1.2'];
const root=new URL('../../../',import.meta.url), sessions=new Map(), calls=[];
const joint='left_hand_index_PIP_joint';
let available=true, minkAvailable=true, sequence=0;
const pose=q=>({[joint]:q});
function hardware(s){return {model_id:s.model_id,hand_side:'left',direct_mode:s.direct_mode,
  ruckig_enabled:!s.direct_mode,collision_protection_enabled:!s.direct_mode&&s.collision_mode!=='off',
  collision_mode:s.collision_mode,armed:!!s.armed,connected:!!s.connected,load_state:s.load_state,
  command_joint_angles_rad:pose(0),ruckig_joint_angles_rad:pose(0),
  linear_strokes_mm:{},rotary_positions_deg:{},target_ready:true,sample_ticks:0,
  local_send_hz:0,server_time:performance.now()/1000,browser_epoch:1,tracking_transition:{phase:'tracking'}};}
const viewer=`export class HandViewer {
  constructor(){this.pose={};this.poses=[];this.robot={root:{visible:true}};}
  async load(){this.pose={};this.poses=[];return {initial_pose:{${joint}:0}};}
  setPose(p){this.pose=p;this.poses.push(p);} dispose(){} resetView(){}
} export class SkeletonViewer {setPoints(){} dispose(){} resetView(){}}`;
const server=createServer(async(req,res)=>{
  try {
    const pathname=new URL(req.url,'http://fixture').pathname;
    if(pathname.startsWith('/api/')){
      let text='';for await(const chunk of req)text+=chunk;
      const body=text?JSON.parse(text):{};calls.push({path:pathname,...body});
      const s=sessions.get(body.session);let result;
      if(pathname==='/api/health')result={models,a30_control_available:available,a32_control_available:available,
        command_compensation:{max_gain:2,defaults:{enabled:false,
          fingers:{thumb:true,index:true,mid:true,ring:true,pinky:true},gains:{index_PIP_joint:1.1,pinky_DIP_joint:.8}}},
        a32_collision_modes:Object.fromEntries(models.map(m=>[m,minkAvailable ? ['off','mink'] : ['off']]))};
      else if(pathname==='/api/session'){
        const id=`s${sessions.size+1}`;const entry={...body,session:id};sessions.set(id,entry);
        result={...entry,pose:pose(0),init_pose:pose(0),joint_limits:{[joint]:[0,2]},hardware:available?hardware(entry):null};
      }else if(pathname==='/api/command-compensation'){
        s.command_compensation=body.command_compensation;
        result={revision:body.revision,command_compensation:s.command_compensation};
      }else if(pathname==='/api/webxr/create')result={entry_path:'/quest',pairing_code:'SYNTHETIC',combined_frame:true};
      else if(pathname==='/api/webxr/latest'){
        const q=(++sequence%5)/5+.1;
        result={connected:true,revision:sequence,age_ms:0,source:'webxr',hand:{label:'Left',world:Array.from({length:21},()=>[0,0,0])},
          update:{sequence,tracking:true,solve_ms:1,direct_mode:s.direct_mode,pose:pose(q),retarget_joint_angles_rad:pose(q),
            command_joint_angles_rad:pose(0),hardware:available?hardware(s):null}};
      }else if(pathname.endsWith('/control')){
        if(body.action==='disconnect'){s.connected=false;s.armed=false;}
        if(body.action==='soft_off'){s.armed=false;s.load_state='off';}
        if(body.action==='restore_load')s.load_state='on';
        if(body.action==='arm')s.armed=!!body.enabled;
        result=hardware(s);
      }else if(pathname==='/api/stop'){s.stopped=true;s.armed=false;result={ok:true};}
      else if(pathname==='/api/feedback-pose')result={valid:false,missing:[joint]};
      else result={};
      res.setHeader('Content-Type','application/json');res.end(JSON.stringify(result));return;
    }
    if(pathname==='/viewer.js'){res.setHeader('Content-Type','text/javascript');res.end(viewer);return;}
    const path=pathname==='/'?'online_control/online_motion_track/static/index.html'
      :pathname.startsWith('/shared/')?'online_control'+pathname
      :'online_control/online_motion_track/static'+pathname;
    let content=await readFile(new URL(path,root));
    if(pathname==='/app.js')content=Buffer.from(content.toString()+`
      window.directTest={get viewer(){return viewer;},get session(){return session;},
        get active(){return active;},sdk:a32Panel};`);
    res.setHeader('Content-Type',pathname.endsWith('.js')?'text/javascript':pathname.endsWith('.css')?'text/css':pathname.endsWith('.png')?'image/png':'text/html');
    res.end(content);
  }catch(error){res.writeHead(500);res.end(error.message);}
});
await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
const browser=await chromium.launch({headless:true,...(process.env.CHROME_PATH?{executablePath:process.env.CHROME_PATH}:{})});
const errors=[];let cases=0,latestPage;
try{
  for(const hasControl of [true,false])for(const model of models){
    available=hasControl;
    const page=await browser.newPage();latestPage=page;page.setDefaultTimeout(10000);page.on('pageerror',error=>errors.push(error.message));
    if(hasControl) await page.addInitScript(()=>localStorage.setItem('command-compensation-v1:A3.2_v1.2:left',
      JSON.stringify({enabled:true,gains:{index_PIP_joint:1.23}})));
    await page.goto(`http://127.0.0.1:${server.address().port}/?model=${model}&source=webxr`);
    await page.waitForFunction(()=>window.directTest&&!document.querySelector('#direct-preview').disabled);
    assert.deepEqual(await page.locator('#hand-model option').evaluateAll(options => options.map(option => option.value)), ['A3.2_v1.2']);
    assert.deepEqual(await page.locator('#collision-mode option').evaluateAll(options => options.map(option => option.value)), ['mink', 'off']);
    assert.equal(await page.locator('#collision-mode').inputValue(),'mink');
    assert.match(await page.locator('#direct-preview-note').textContent(),hasControl?/Ruckig 限速/:/预览模式/);
    await page.locator('#gain-edit').click();
    const indexGain=page.locator('#gain-index_PIP_joint');
    assert.equal(await indexGain.inputValue(),hasControl?'1.23':'1.1');
    assert(!await page.locator('#gain-enabled').isChecked());
    assert(await indexGain.isDisabled());
    await page.locator('label:has(#gain-enabled)').click();
    await indexGain.fill('1.35');
    await page.locator('#gain-pinky').uncheck();
    assert(await page.locator('#gain-pinky_DIP_joint').isDisabled());
    await page.locator('label:has(#recording)').click();
    await page.locator('label:has(#direct-preview)').click();
    await page.waitForFunction(()=>!document.querySelector('#direct-preview').disabled);
    assert.equal(await page.locator('#collision-mode').inputValue(),'off');
    assert.equal(await page.locator('#collision-mode').isDisabled(),true);
    assert.match(await page.locator('#direct-preview-note').textContent(),/额外关节平滑已关闭/);
    await page.locator('#start').click();
    await page.waitForFunction(()=>directTest.active&&directTest.viewer.poses.length>=4);
    let id=await page.evaluate(()=>directTest.session.session);
    assert.equal(sessions.get(id).direct_mode,true);assert.equal(sessions.get(id).collision_mode,'off');
    assert.equal(sessions.get(id).command_compensation.gains.index_PIP_joint,1.35);
    assert.equal(sessions.get(id).command_compensation.fingers.pinky,false);
    assert(await indexGain.isEnabled());
    assert(await page.evaluate(()=>new Set(directTest.viewer.poses.map(p=>p.left_hand_index_PIP_joint)).size>=3),
      `${model}: unarmed direct preview must move despite a stationary command pose`);
    // Simulate an armed native session only in fixture state. No transport is opened.
    if(hasControl){
      sessions.get(id).connected=true;sessions.get(id).armed=true;
      await page.waitForFunction(()=>directTest.sdk.state.armed===true);
    }
    const applied=()=>page.waitForFunction(()=>document.querySelector('#gain-sync').textContent==='系数已同步');
    const liveStart=calls.length;
    await indexGain.fill('1.4');
    await indexGain.fill('1.42');
    await applied();
    assert.equal(sessions.get(id).command_compensation.gains.index_PIP_joint,1.42);
    await page.route('**/api/command-compensation',route=>route.fulfill({
      status:503,json:{error:'temporary failure'},
    }),{times:1});
    await indexGain.fill('1.43');
    await page.locator('#gain-retry').waitFor({state:'visible'});
    assert.equal(sessions.get(id).command_compensation.gains.index_PIP_joint,1.42);
    await page.locator('#gain-retry').click();
    await applied();
    assert.equal(sessions.get(id).command_compensation.gains.index_PIP_joint,1.43);
    await indexGain.fill('3');
    await page.locator('#gain-ring').uncheck();
    await applied();
    assert.equal(sessions.get(id).command_compensation.fingers.ring,false);
    assert.equal(await indexGain.inputValue(),'1.43');
    await page.locator('#gain-index').uncheck();
    await applied();
    assert.equal(sessions.get(id).command_compensation.fingers.index,false);
    assert(await indexGain.isDisabled());
    await page.locator('label:has(#gain-enabled)').click();
    await applied();
    assert.equal(sessions.get(id).command_compensation.enabled,false);
    await page.locator('#gain-reset').click();
    await applied();
    assert.equal(sessions.get(id).command_compensation.gains.index_PIP_joint,1.1);
    assert.equal(await page.evaluate(()=>directTest.session.session),id);
    assert.equal(!!sessions.get(id).armed,hasControl);
    assert(!calls.slice(liveStart).some(c=>c.path==='/api/stop'||c.action==='tracking_start'||c.action==='arm'));
    if(hasControl){
      assert(await page.locator('#a32-restore-load').isDisabled());
      page.once('dialog',dialog=>dialog.accept());
      await page.locator('#a32-soft-off').click();
      await page.waitForFunction(()=>directTest.sdk.state.load_state==='off');
      assert(await page.locator('#a32-arm').isDisabled());
      assert(await page.locator('#a32-home').isDisabled());
      await page.locator('#a32-restore-load').click();
      await page.waitForFunction(()=>directTest.sdk.state.load_state==='on');
      assert(!sessions.get(id).armed);
      assert(await page.locator('#a32-arm').isEnabled());
    }
    const before=calls.length;
    await page.locator('label:has(#direct-preview)').click();
    await page.waitForFunction(()=>!document.querySelector('#direct-preview').disabled&&directTest.session===null);
    assert.equal(await page.evaluate(()=>directTest.active),false);
    assert.equal(sessions.get(id).stopped,true);
    if(hasControl)assert(calls.slice(before).some(c=>c.action==='disconnect'));
    assert(!calls.slice(before).some(c=>c.action==='arm'&&c.enabled),'mode switch must never arm');
    assert.equal(await page.locator('#collision-mode').isDisabled(),false);
    assert.equal(await page.locator('#collision-mode').inputValue(),'off');
    await page.locator('#collision-mode').selectOption('mink');
    assert(!await page.locator('#gain-enabled').isChecked());
    assert(await indexGain.isDisabled());
    await page.locator('#start').click();
    await page.waitForFunction(()=>directTest.active&&directTest.session!==null);
    id=await page.evaluate(()=>directTest.session.session);
    assert.equal(sessions.get(id).direct_mode,false);assert.equal(sessions.get(id).collision_mode,'mink');
    assert.equal(sessions.get(id).command_compensation.enabled,false);
    await page.locator('label:has(#gain-enabled)').click();
    await applied();
    assert.equal(sessions.get(id).command_compensation.enabled,true);
    assert(await indexGain.isEnabled());
    await page.locator('label:has(#direct-preview)').click();
    await page.waitForFunction(()=>!document.querySelector('#direct-preview').disabled&&directTest.session===null);
    assert.equal(sessions.get(id).stopped,true);assert.equal(await page.locator('#collision-mode').inputValue(),'off');
    await page.close();cases++;
  }
  minkAvailable=false;
  const page=await browser.newPage();latestPage=page;page.on('pageerror',error=>errors.push(error.message));
  await page.goto(`http://127.0.0.1:${server.address().port}/?model=${models[0]}&source=webxr`);
  await page.waitForFunction(()=>window.directTest&&!document.querySelector('#direct-preview').disabled);
  assert.equal(await page.locator('#collision-mode').inputValue(),'off');
  assert.equal(await page.locator('#collision-mode option[value=mink]').isDisabled(),true);
  await page.close();
  assert.deepEqual(errors,[]);
  console.log(`PASS ${cases} A3.2 v1.2 UI cases (control/preview-only): collision selection, start, moving preview and direct-mode teardown; synthetic APIs only.`);
}catch(error){console.error({errors,notice:await latestPage?.locator('#notice').textContent(),calls:calls.slice(-5)});throw error;}
finally{await browser.close();await new Promise(resolve=>server.close(resolve));}
