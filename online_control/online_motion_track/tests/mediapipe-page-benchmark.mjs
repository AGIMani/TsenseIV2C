// Run against a local tracking service with MEDIAPIPE_HAND_IMAGE pointing to the
// upstream MediaPipe right_hands.jpg fixture. No camera or robot is opened.
import { chromium } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import assert from 'node:assert/strict';

const url = new URL(process.env.TRACK_URL || 'https://127.0.0.1:8766');
assert.ok(['localhost', '127.0.0.1', '[::1]'].includes(url.hostname));
if (!process.env.MEDIAPIPE_HAND_IMAGE) throw Error('Set MEDIAPIPE_HAND_IMAGE to right_hands.jpg');
const image = await readFile(process.env.MEDIAPIPE_HAND_IMAGE);
const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH,
  headless: process.env.HEADLESS === '1',
  args: ['--use-fake-device-for-media-stream', '--use-fake-ui-for-media-stream'],
});
try {
  const page = await browser.newPage({viewport:{width:1440,height:980}, ignoreHTTPSErrors:true});
  await page.route('**/api/a32/control', route => {
    const action = route.request().postDataJSON()?.action;
    assert.ok(['status', 'tracking_start', 'disable', 'disconnect'].includes(action), action);
    return route.continue();
  });
  await page.addInitScript(image => {
    navigator.mediaDevices.getUserMedia = async () => {
      const img = new Image();
      img.src = image;
      await img.decode();
      const canvas = document.createElement('canvas');
      canvas.width = 640; canvas.height = 480;
      const ctx = canvas.getContext('2d');
      const w = img.width / 2, h = img.height, scale = Math.min(620 / w, 460 / h);
      let i = 0;
      function draw() {
        ctx.fillStyle = 'white'; ctx.fillRect(0, 0, 640, 480);
        ctx.drawImage(img, w, 0, w, h, (640-w*scale)/2 + 5*Math.sin(++i/12),
          (480-h*scale)/2, w*scale, h*scale);
      }
      draw(); setInterval(draw, 1000/30);
      return canvas.captureStream(30);
    };
    const original = window.fetch;
    window.samples = [];
    window.fetch = async function(url, options) {
      if (url !== '/api/frame') return original.apply(this, arguments);
      const sent = performance.now(), packet = JSON.parse(options.body);
      const response = await original.apply(this, arguments);
      void response.clone().json().then(result => {
        samples.push({sent,tracking:result.tracking,clock:packet.camera_clock,
          inference:packet.inference_ms,solve:result.solve_ms,atSolve:result.source_age_at_solve_ms,response:performance.now()-packet.timestamp_ms});
      });
      return response;
    };
  }, 'data:image/jpeg;base64,' + image.toString('base64'));
  url.searchParams.set("source", "mediapipe");
  await page.goto(url.href);
  await page.locator('#start:not([disabled])').waitFor();
  await page.selectOption('#side', 'right');
  await page.locator('#start:not([disabled])').click();
  await page.waitForFunction(() => samples.length >= 165, null, {timeout:60000});
  const samples = await page.evaluate(() => window.samples.slice(45,165));
  const tracked = samples.filter(s => s.tracking);
  assert.ok(tracked.length >= samples.length * .95, 'fixture hand must be tracked');
  const percentile = (values, p) => +values.sort((a,b)=>a-b)[Math.floor((values.length-1)*p)].toFixed(2);
  const summary = values => ({p50:percentile(values,.5),p95:percentile(values,.95)});
  console.log({delegate:await page.locator("#gpu-badge").innerText(),frames:samples.length, tracked:tracked.length, clock:samples[0].clock,
    updates_per_second:1000*(samples.length-1)/(samples.at(-1).sent-samples[0].sent),
    inference_ms:summary(samples.map(s=>s.inference)), solve_ms:summary(tracked.map(s=>s.solve)),
    frame_to_solve_ms:tracked.every(s=>Number.isFinite(s.atSolve))?summary(tracked.map(s=>s.atSolve)):null,
    frame_to_response_ms:summary(samples.map(s=>s.response)),
    send_interval_ms:summary(samples.slice(1).map((s,i)=>s.sent-samples[i].sent))});
  await page.locator('#start').click();
  await page.waitForFunction(() => document.querySelector('#start').innerText.includes('开始识别'));
} finally {
  await browser.close();
}
