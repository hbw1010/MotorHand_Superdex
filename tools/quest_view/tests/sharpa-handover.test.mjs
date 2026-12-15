import test from 'node:test';
import assert from 'node:assert/strict';
import {html, panel} from './sharpa-panel.mjs';

const manual = {
  robot: 'sharpa', running: true, running_simulated: true, mode: 'takeover',
  can_takeover: true, takeover: true, pid: 42, frame_age_ms: 15,
};
const blocked = {
  ...manual, handover_blocked: true, handover_reason: 'grasp_conflict',
  protected_fingers: [true, false, true, false, true],
};

test('第三栏默认 Sharpa，切换到 Wuji 后仍可手动扫描所有型号', async () => {
  assert.match(html, /data-robot="sharpa" aria-pressed="true"/);
  assert.match(html, /data-robot="wuji" aria-pressed="false"/);
  const ui = await panel();
  assert.match(ui.heading.textContent, /Sharpa WaveSE.*22/);
  await ui.update({robot: 'sharpa'});
  assert.equal(ui.demo.hidden, true);
  await ui.update({robot: 'wuji'});
  assert.match(ui.heading.textContent, /WujiHand2.*20/);
  assert.equal(ui.demo.hidden, false);
  await ui.discover.handlers.click();
  assert.deepEqual(ui.posts[0].payload, {action: 'discover', robot: 'auto', auto_connect: true});
});

test('交还被拒保留人工控制，显示原因和受保护手指，轮询不自动重试', async () => {
  assert.match(html, /id="sharpa-handover"/);
  const ui = await panel();
  await ui.update(manual);
  assert.match(ui.takeover.textContent, /交还控制/);
  ui.replyState = blocked;
  await ui.takeover.handlers.click();
  assert.deepEqual(ui.posts[0].payload, {action: 'set_takeover', takeover: false, pid: 42, robot: 'sharpa'});
  assert.match(ui.badge.textContent, /仍由人手控制/);
  assert.match(ui.handover.textContent, /抓握/);
  assert.match(ui.handover.textContent, /拇指、中指、小指/);
  assert.match(ui.takeover.textContent, /重新交还/);
  for (const [reason, explanation] of [
    ['pose_mismatch', /姿态/], ['stale_action', /过期/], ['contact_lost', /接触/],
  ]) {
    await ui.update({...blocked, handover_reason: reason});
    assert.match(ui.handover.textContent, explanation);
    assert.match(ui.handover.textContent, /再交还/);
  }
  ui.setLang('en');
  assert.match(ui.badge.textContent, /manual control/i);
  assert.match(ui.handover.textContent, /Thumb, Middle, Pinky/);
  assert.equal(ui.posts.length, 1);
  await ui.space();
  assert.equal(ui.posts.length, 2);
  assert.equal(ui.posts[1].payload.takeover, false);
});

test('过渡期可直接重新接管，暂停前的演示仍禁止直接接管', async () => {
  const ui = await panel();
  const demo = {...manual, robot: 'wuji', takeover: false, demo_running: true, demo_simulated: true};
  await ui.update(demo);
  await ui.space();
  assert.equal(ui.posts.length, 0);
  assert.match(ui.message.textContent, /暂停演示/);
  await ui.update({...demo, handover_blending: true});
  assert.match(ui.badge.textContent, /交还过渡/);
  assert.equal(ui.takeover.disabled, false);
  await ui.space();
  assert.deepEqual(ui.posts[0].payload, {action: 'set_takeover', takeover: true, pid: 42, robot: 'wuji'});
  await ui.update({...demo, playback_paused: true, homing_to_takeover: true});
  assert.equal(ui.takeover.disabled, true);
  await ui.space();
  assert.equal(ui.posts.length, 1);
});

test('轮询中断或回执超时后不再使用旧状态，连续点击只发一次，急停不受影响', async () => {
  const ui = await panel();
  await ui.update(blocked);
  await ui.update(new Error('断开'));
  assert.equal(ui.takeover.disabled, true);
  await ui.space();
  assert.equal(ui.posts.length, 0);
  await ui.update(blocked);
  ui.fail = true;
  await ui.takeover.handlers.click();
  await ui.space();
  assert.equal(ui.posts.length, 1);
  await ui.update(blocked);
  ui.fail = false;
  ui.hold = true;
  ui.stoppedState = {...manual, running: false, can_takeover: false, pid: null};
  const pending = ui.takeover.handlers.click();
  await ui.space();
  await ui.takeover.handlers.click();
  await ui.stop.handlers.click();
  ui.release();
  await pending;
  assert.deepEqual(ui.posts.map(p => p.payload.action), ['set_takeover', 'set_takeover', 'stop']);
  assert.equal(ui.takeover.disabled, true, '延迟的控制权回执不能覆盖急停结果');
  await ui.update({...blocked, running: false, pid: null});
  assert.equal(ui.handover.textContent, '');
  assert.equal(ui.takeover.disabled, true);
});

test('Sharpa 交还等待新观测时保留人工，按空格不会重复请求', async () => {
  const ui = await panel();
  await ui.update({...manual, frame:{handover_replanning:true}});
  assert.match(ui.badge.textContent, /等待.*观测.*人手/);
  assert.match(ui.handover.textContent, /当前姿态/);
  assert.equal(ui.takeover.disabled, true);
  assert.equal(ui.stop.disabled, false);
  await ui.space();
  assert.deepEqual(ui.posts, []);
  ui.setLang('en');
  assert.match(ui.badge.textContent, /observation.*manual/i);
  assert.doesNotMatch(ui.handover.textContent, /model|inference|policy/i);
});

test('Sharpa 边播边回正，受保护手指保持握持且可再接管调整', async () => {
  const ui = await panel();
  await ui.update(manual);
  assert.match(ui.handover.textContent, /无需手动对齐/);
  assert.match(ui.handover.textContent, /继续播放.*平滑跟上当前.*轨迹/);
  const state = {...manual, takeover:false, frame:{
    held_fingers:[false,true,true,false,false],
  }};
  await ui.update({...state, handover_blending:true});
  assert.match(ui.badge.textContent, /播放.*回正/);
  assert.match(ui.handover.textContent, /继续播放.*平滑跟上当前.*轨迹/);
  assert.equal(ui.takeover.disabled, false);
  ui.setLang('en');
  assert.match(ui.handover.textContent, /playback continues.*smoothly.*current trajectory/i);
  ui.setLang('zh');
  assert.match(ui.handover.textContent, /食指、中指/);
  await ui.update(state);
  assert.doesNotMatch(ui.handover.textContent, /相对动作|正在.*回正/);
  assert.match(ui.handover.textContent, /食指、中指.*保持.*目标.*重新接管/);
  assert.doesNotMatch(ui.handover.textContent, /复原|对齐|在线模型|推理/);
  ui.setLang('en');
  assert.doesNotMatch(ui.handover.textContent, /relative|remaining motion/i);
  assert.match(ui.handover.textContent, /Index, Middle.*take over/i);
  await ui.space();
  assert.equal(ui.posts.at(-1).payload.takeover, true);
  await ui.update({...state, running:false});
  assert.equal(ui.handover.textContent, '');
});

test('Sharpa 的交还提示不要求手动复原，Wuji 保持已有交还提示', async () => {
  const ui = await panel();
  await ui.update({...blocked, handover_reason:'pose_mismatch'});
  assert.doesNotMatch(ui.handover.textContent, /待姿态接近|对齐|回到接管/);
  await ui.update({...manual, robot:'wuji', frame:{handover_replanning:true}});
  assert.equal(ui.takeover.disabled, false);
  assert.equal(ui.handover.textContent, '');
  await ui.update({...manual, robot:'wuji', takeover:false, frame:{held_fingers:[true,true,true,true,true]}});
  assert.equal(ui.handover.textContent, '');
});
