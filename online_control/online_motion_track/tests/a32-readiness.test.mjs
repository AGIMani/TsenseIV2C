import assert from 'node:assert/strict';
import test from 'node:test';
import {A32SdkPanel} from '../static/a32-sdk-control.js';

test('A3.2 v1.2 output requires tracking and connection, and accepts missing or stale joint feedback', async () => {
  const previous = globalThis.document;
  const elements = new Map();
  globalThis.document = {getElementById(id) {
    if (!elements.has(id)) elements.set(id, {value: '', addEventListener() {}});
    return elements.get(id);
  }};
  try {
    const calls = [];
    const session = {session: 'simulated'};
    let running = true;
    const panel = new A32SdkPanel({
      api: async (_url, body) => { calls.push(body); return {...panel.state, armed: body.enabled}; },
      ensureSession: async () => session, currentSession: () => session,
      isRunning: () => running, notice() {}, record() {}, display() {},
    });
    panel.begin = () => {}; // No polling or device access in this UI test.
    for (const model of ['A3.2_v1.2']) {
      panel.configure(model, 'left', true);
      panel.update({connected: true, ready: false, feedback_valid: false,
        telemetry_age_ms: -1, telemetry_seen: false, target_ready: true, seed_missing: Array(20).fill('joint')});
      assert.equal(elements.get('a32-arm').disabled, false);
      assert.equal(elements.get('a32-arm').title, '');
      panel.update({...panel.state, telemetry_seen: true, target_ready: false, hand_recent: false});
      assert.equal(elements.get('a32-arm').disabled, false);
      assert.equal(elements.get('a32-arm').title, '');
      assert.match(elements.get('a32-sdk-detail').textContent, /缺失关节使用软件姿态/);
      panel.update({...panel.state, feedback_valid: true, telemetry_age_ms: 0, seed_missing: []});
      assert.equal(elements.get('a32-arm').disabled, false);
      panel.update({...panel.state, telemetry_units: {self_current: 'A', external_current: 'A'}});
      assert.match(elements.get('a32-sdk-detail').textContent, /电流反馈 A/);
      assert.doesNotMatch(elements.get('a32-sdk-detail').textContent, /找零/);
      for (const collision_mode of ['off']) {
        panel.update({...panel.state, collision_mode, sample_collision_ready: false});
        assert.equal(elements.get('a32-arm').disabled, false);
        assert.match(elements.get('a32-sdk-detail').textContent, /碰撞保护关闭/);
      }
      await panel.command('arm');
      assert.equal(calls.at(-1).enabled, true);
      assert.equal(elements.get('a32-arm').textContent, '关闭实时下发');
      panel.update({...panel.state, collision_mode: 'mink', sample_collision_ready: false});
      assert.match(elements.get('a32-sdk-detail').textContent, /C\+\+ Mink · 轨迹预检/);
      assert.equal(elements.get('a32-sdk-state').textContent, 'SDK 实时下发中');
      panel.update({...panel.state, armed: false, target_ready: false});
      assert.equal(elements.get('a32-arm').disabled, false);
      for (const pending_load of ['off', 'on']) {
        panel.update({...panel.state, load_state:'unconfirmed', pending_load});
        assert.match(elements.get('a32-load-state').textContent, /等待.*回执/);
        assert.equal(elements.get('a32-arm').disabled, true);
        assert.equal(elements.get('a32-connect').disabled, false);
        assert.equal(elements.get('a32-stop').disabled, false);
      }
      panel.update({...panel.state, load_state:'on', pending_load:''});
      assert.equal(elements.get('a32-arm').disabled, false);
      running = false; panel.render();
      assert.equal(elements.get('a32-arm').disabled, true);
      running = true;
      panel.update({...panel.state, arm_issue: '外接拇指电机 M1 报告故障'});
      assert.equal(elements.get('a32-arm').disabled, true);
      assert.match(elements.get('a32-arm').title, /故障/);
      panel.update({...panel.state, arm_issue: ''});
      panel.update({...panel.state, target_ready: true, homing_active: true});
      assert.equal(elements.get('a32-arm').disabled, true);
      panel.update({...panel.state, homing_active: false, connected: false});
      assert.equal(elements.get('a32-arm').disabled, true);
    }
  } finally { globalThis.document = previous; }
});
