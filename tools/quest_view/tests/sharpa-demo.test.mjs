import test from 'node:test';
import assert from 'node:assert/strict';
import {html, panel} from './sharpa-panel.mjs';
import {translateDemoStage} from '../i18n.mjs';

const ready = {
  robot:'sharpa', hand:'right', hand_model:'16dof', running:false, running_simulated:false,
  binary_ready:true, sim_binary_ready:true, servo_home_busy:false, demo_running:false,
  device_connected:true, serial:'TEST-SN', pn:'WaveSE-R-01', firmware:'3.0.10',
  glove_port:'mock', sharpa_demo_real_ready:true, sharpa_demo_supported:true,
};
const sim = {...ready, running:true, running_simulated:true, demo_running:true, demo_simulated:true,
  can_takeover:true, takeover:false, pid:17, playback_paused:true, demo_stage:'3/4 合拢抓握',
  serial:'SIM-SHARPA-RIGHT', device_connected:false, sharpa_demo_real_ready:false};

test('旧服务没有 Sharpa 演示能力时不发起任何演示请求，避免旧接口切换到 Wuji', async () => {
  const ui = await panel();
  ui.accept = true;
  await ui.update({...ready, sharpa_demo_supported:undefined});
  assert.match(ui.demoNotice.textContent, /服务.*更新|旧版服务/);
  assert.equal(ui.demo.disabled, true);
  assert.equal(ui.realDemo.disabled, true);
  await ui.demo.handlers.click();
  await ui.realDemo.handlers.click();
  assert.deepEqual(ui.posts, []);
  await ui.update(ready);
  assert.equal(ui.demoNotice.textContent, '');
});

test('Sharpa 右手 16 轴支持虚拟手套演示与中英文阶段名称', async () => {
  const ui = await panel();
  await ui.update(ready);
  assert.equal(ui.demo.hidden, false);
  assert.equal(ui.realDemo.hidden, false);
  assert.doesNotMatch(ui.demo.title, /球/);
  await ui.demo.handlers.click();
  assert.doesNotMatch(ui.message.textContent, /球/);
  assert.equal(ui.posts[0].url, '/api/v1/sharpa');
  const request = ui.posts[0].payload;
  assert.equal(request.robot, 'sharpa');
  assert.equal(request.action, 'start_demo');
  assert.equal(request.hand, 'right');
  assert.equal(request.glove_model, '16dof');
  assert.ok(request.simulation && request.fake_glove && !request.execute && !request.serial);
  for (const stage of ['1/4 张手展开', '2/4 四指依次屈伸', '3/4 合拢抓握', '4/4 保持后松开']) {
    assert.notEqual(translateDemoStage(stage, 'en'), stage);
    assert.equal(translateDemoStage(stage, 'zh'), stage);
  }
  // 页面切换手套型号会重新加载，因此另建一次 12 轴首屏。
  const twelve = await panel({...ready, hand_model:'12dof'});
  assert.equal(twelve.demo.hidden, true);
  assert.equal(twelve.realDemo.hidden, true);
  await ui.update({...ready, hand:'left'});
  assert.equal(ui.realDemo.hidden, true);
});

test('真机演示只允许确认当前 Sharpa，故障、手套不匹配或失能未确认时拒绝', async () => {
  const ui = await panel();
  for (const wrong of [{sharpa_demo_real_ready:false}, {device_connected:false}, {last_error:'故障'},
                        {hand:'left'}, {serial:'SIM-SHARPA-RIGHT'}]) {
    await ui.update({...ready, ...wrong});
    await ui.realDemo.handlers.click();
  }
  assert.equal(ui.posts.length, 0);
  assert.equal(ui.confirmations.length, 0);
  await ui.update(ready);
  await ui.realDemo.handlers.click();
  assert.match(ui.confirmations[0], /Sharpa WaveSE.*TEST-SN/);
  assert.match(ui.confirmations[0], /16 轴手套.*mock/);
  assert.match(ui.confirmations[0], /空手演示，请勿持物/);
  assert.doesNotMatch(ui.confirmations[0], /Wuji/);
  assert.equal(ui.posts.length, 0);
  ui.setLang('en');
  await ui.realDemo.handlers.click();
  assert.match(ui.confirmations[1], /TEST-SN.*mock/);
  assert.match(ui.confirmations[1], /do not hold.*object/i);
  ui.accept = true;
  await ui.realDemo.handlers.click();
  const msg = ui.posts[0].payload;
  assert.equal(msg.robot, 'sharpa');
  assert.equal(msg.serial, ready.serial);
  assert.equal(msg.glove_port, ready.glove_port);
  assert.equal(msg.pn, ready.pn);
  assert.ok(msg.execute && !msg.simulation && !msg.fake_glove);
});

test('暂停继续只作用于当前演示，虚拟手势只能在纯仿真接管后发送', async () => {
  const ui = await panel();
  await ui.update({...sim, playback_paused:false});
  assert.equal(ui.simStart.disabled, true);
  assert.equal(ui.realStart.disabled, true);
  assert.equal(ui.stop.disabled, false);
  await ui.demo.handlers.click();
  await ui.update(sim);
  assert.equal(ui.homeHold.hidden, true);
  assert.equal(ui.homeStop.hidden, true);
  assert.doesNotMatch(ui.badge.textContent, /回零待接管/);
  await ui.demo.handlers.click();
  assert.deepEqual(ui.posts.map(p => p.payload.action), ['pause_demo','resume_demo']);
  assert.ok(ui.posts.every(p => p.payload.robot === 'sharpa' && p.payload.pid === 17));
  const taken = {...sim, playback_paused:false, takeover:true, demo_virtual_input_ready:true};
  for (const bad of [{demo_virtual_input_ready:false}, {demo_simulated:false}, {running_simulated:false},
                     {takeover:false}, {robot:'wuji'}, {can_takeover:false}]) {
    await ui.update({...taken, ...bad});
    assert.equal(ui.virtualPanel.hidden, true);
    await ui.grip.handlers.click();
  }
  assert.equal(ui.posts.length, 2);
  for (const gesture of ['index','grip','restore']) {
    await ui.update(taken);
    assert.equal(ui.virtualPanel.hidden, false);
    await ui[gesture].handlers.click();
    assert.deepEqual(ui.posts.at(-1).payload, {action:'demo_axes', gesture, robot:'sharpa', pid:17});
  }
  await ui.update(new Error('断开'));
  await ui.restore.handlers.click();
  assert.equal(ui.posts.length, 5);
});

test('停止演示无需先暂停，只停止当前 Sharpa 会话，急停保持独立', async () => {
  const ui = await panel();
  for (const state of [ready, {...sim, robot:'wuji'}, {...sim, demo_running:false}]) {
    await ui.update(state);
    assert.equal(ui.stopDemo.hidden, true);
    await ui.stopDemo.handlers.click();
  }
  assert.deepEqual(ui.posts, []);
  await ui.update({...sim, playback_paused:false});
  assert.equal(ui.stopDemo.hidden, false);
  assert.equal(ui.stopDemo.disabled, false);
  assert.equal(ui.stop.disabled, false);
  ui.replyState = {...ready, exit_code:0};
  await ui.stopDemo.handlers.click();
  assert.deepEqual(ui.posts[0].payload, {action:'stop_demo', robot:'sharpa', pid:17});
  assert.equal(ui.stopDemo.hidden, true);
  assert.match(ui.message.textContent, /演示已停止/);
});

test('虚拟手套的恢复姿态操作为可选，交还提示不再要求复原', async () => {
  const {t} = await import('../i18n.mjs');
  assert.match(t('sharpa.virtual_restore', {}, 'zh'), /可选/);
  assert.match(t('sharpa.virtual_restore', {}, 'en'), /optional/i);
  assert.match(t('sharpa.virtual_tip', {}, 'zh'), /空格.*继续播放.*平滑跟上当前.*轨迹/);
  assert.match(t('sharpa.virtual_tip', {}, 'en'), /playback continues.*current trajectory/i);
  assert.doesNotMatch(t('sharpa.virtual_tip', {}, 'en'), /restore.*before|protected|grip/i);
  assert.doesNotMatch(t('sharpa.virtual_tip', {}, 'zh'), /保护|保持握持/);
  assert.doesNotMatch(html, /data-i18n="sharpa.virtual_tip"[^<]*(?:protected|grip)/i);
  const ui = await panel();
  await ui.update(ready);
  await ui.demo.handlers.click();
  assert.match(ui.message.textContent, /无需手动对齐.*继续播放.*回正/);
});

test('Sharpa 空手演示直接交还所有手指，不渲染持物保护或锁存提示', async () => {
  for (const simulated of [true, false]) {
    const ui = await panel();
    const state = {...sim, demo_simulated:simulated, running_simulated:simulated,
      playback_paused:false, protected_fingers:[true,false,false,false,false],
      frame:{held_fingers:[false,true,false,false,false]}};
    await ui.update({...state, takeover:true});
    assert.match(ui.handover.textContent, /空格直接交还.*所有手指.*平滑/);
    assert.doesNotMatch(ui.handover.textContent, /保持握持|接触|保护/);
    ui.replyState = {...state, handover_blending:true};
    await ui.space();
    assert.deepEqual(ui.posts[0].payload, {action:'set_takeover', takeover:false, robot:'sharpa', pid:17});
    assert.match(ui.handover.textContent, /继续播放.*所有手指.*平滑.*重新接管/);
    assert.doesNotMatch(ui.handover.textContent, /食指|拇指|握持|接触|保护/);
    ui.setLang('en');
    assert.match(ui.handover.textContent, /playback continues.*all fingers.*smoothly/i);
    assert.doesNotMatch(ui.handover.textContent, /index|thumb|grip|protected/i);
    await ui.update(state);
    assert.equal(ui.handover.textContent, '');
  }
});

test('旧版 Sharpa 演示交还受阻时明确保留人工控制，提示手动停止重启', async () => {
  const ui = await panel();
  for (const reason of ['grasp_conflict', 'contact_lost', 'pose_mismatch']) {
    await ui.update({...sim, takeover:true, playback_paused:false, demo_virtual_input_ready:true,
      handover_blocked:true, handover_reason:reason, protected_fingers:[false,true,true,false,false]});
    assert.match(ui.badge.textContent, /受阻.*仍由人手控制/);
    assert.match(ui.handover.textContent, /旧版.*仍由人手控制.*手动停止.*启动新版/);
    assert.doesNotMatch(ui.handover.textContent, /确认接触|保护|握持|直接交还/);
    assert.equal(ui.virtualPanel.hidden, true);
    assert.equal(ui.takeover.disabled, true);
    assert.equal(ui.stopDemo.disabled, false);
    assert.equal(ui.stop.disabled, false);
    await ui.space();
  }
  assert.deepEqual(ui.posts, []);
  ui.setLang('en');
  assert.match(ui.handover.textContent, /manual control.*stop.*start.*updated/i);
});

test('新版演示动作过期时保留真实原因，不当作旧版握持冲突', async () => {
  const ui = await panel();
  await ui.update({...sim, takeover:true, playback_paused:false, handover_blocked:true,
    handover_reason:'stale_action', frame:{handover_mode:'demo'}});
  assert.match(ui.handover.textContent, /过期/);
  assert.doesNotMatch(ui.handover.textContent, /旧版/);
  assert.equal(ui.takeover.disabled, false);
});

test('Sharpa 演示边播边回正时不能暂停，可以再接管、普通停止或急停', async () => {
  for (const simulated of [true, false]) {
    const ui = await panel();
    const moving = {...sim, demo_simulated:simulated, running_simulated:simulated,
      playback_paused:false, handover_blending:true};
    await ui.update(moving);
    const demo = simulated ? ui.demo : ui.realDemo;
    assert.equal(demo.disabled, true);
    assert.match(demo.textContent, /回正/);
    assert.equal(ui.takeover.disabled, false);
    assert.equal(ui.stopDemo.disabled, false);
    assert.equal(ui.stop.disabled, false);
    await demo.handlers.click();
    assert.deepEqual(ui.posts, []);
    await ui.space();
    assert.equal(ui.posts.at(-1).payload.takeover, true);
    await ui.update({...moving, handover_blending:false});
    assert.equal(demo.disabled, false);
    assert.match(demo.textContent, /暂停演示/);
  }
});

test('等待观测时不重复交还，不移动虚拟手套，停止仍可用', async () => {
  const ui = await panel();
  await ui.update({...sim, takeover:true, demo_virtual_input_ready:true, playback_paused:false,
    frame:{handover_replanning:true}});
  assert.equal(ui.takeover.disabled, true);
  assert.equal(ui.virtualPanel.hidden, true);
  assert.equal(ui.stopDemo.disabled, false);
  assert.equal(ui.stop.disabled, false);
  await ui.space();
  await ui.takeover.handlers.click();
  await ui.grip.handlers.click();
  assert.deepEqual(ui.posts, []);
});
