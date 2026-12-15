import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {t, translateBackendText} from '../i18n.mjs';

const html = readFileSync(new URL('../../ve33_sharpa.html', import.meta.url), 'utf8');
const script = readFileSync(new URL('../../ve33_sharpa.js', import.meta.url), 'utf8')
  .replace(/^import \{[^}]*\} from '[^']+';/gm, '');
const hardware = {
  robot: 'sharpa', serial: 'TEST-SN', hand: 'right', hand_model: '16dof',
  device_connected: true, running: false, running_simulated: false, glove_port: 'mock',
  servo_home_target: 'dual', servo_home_busy: false, pid: null,
};

// 运行真实控制脚本，网络、时钟调度和 DOM 事件全部隔离。
async function panel() {
  const posts = [], confirmations = [], elements = new Map();
  let lang = 'zh', onLanguage, nextPoll, state, release;
  const events = () => ({
    dataset: {}, style: {}, options: [], handlers: {},
    addEventListener(name, fn) { this.handlers[name] = fn; },
    replaceChildren() {}, setAttribute() {},
  });
  const window = events();
  const tab = events();
  tab.dataset.task = 'local_grasp';
  function element(id) {
    if (id === '#sharpa-chart-wrap') return null;
    if (!elements.has(id)) elements.set(id, events());
    return elements.get(id);
  }
  const api = {
    home: element('#global-servo-home'), stop: element('#sharpa-stop'), message: element('#sharpa-message'),
    record: element('#sharpa-btn-record'), tab, posts, confirmations,
    async update(s) { state = s; await nextPoll(); },
    setLang(value) { lang = value; onLanguage(); },
    click() { return this.home.handlers.click(); },
    escape() { window.handlers.keydown({key: 'Escape', target: {tagName: 'SELECT'}, preventDefault() {}}); },
    release() { release(); },
  };
  vm.runInNewContext(script, {
    window, document: {querySelector: element, querySelectorAll: selector => selector.startsWith('#task-tabs') ? [tab] : []},
    initLangToggle() {}, onLangChange(fn) { onLanguage = fn; },
    loadSavedViewMode: () => 'table', t: (key, vars) => t(key, vars, lang),
    translateBackendText: text => translateBackendText(text, lang), AbortSignal,
    setTimeout(fn) { nextPoll = fn; },
    confirm(message) { confirmations.push(message); return Boolean(api.accept); },
    async fetch(url, options) {
      if (options.method !== 'POST') {
        if (state instanceof Error) throw state;
        return {ok: true, json: async () => ({sharpa: state})};
      }
      const payload = JSON.parse(options.body);
      posts.push({url, payload});
      if (payload.action === 'servo_home') {
        if (api.reject) return {ok:false, status:400, json:async () => ({status:state, ...api.reject})};
        if (api.fail) throw new Error('通信中断');
        if (api.hold) await new Promise(resolve => { release = resolve; });
      }
      return {ok: true, json: async () => ({ok: true, status: state, result: api.result})};
    },
  });
  await new Promise(resolve => setImmediate(resolve));
  return api;
}

test('第三栏在状态缺失、过期、被阻止或仿真时不会发起双端真机回零', async () => {
  assert.match(html, /<button[^>]*id="global-servo-home"[^>]*\bdisabled\b/);
  const ui = await panel();
  ui.accept = true;
  await ui.click();
  for (const blocked of [
    {servo_home_target: 'blocked'}, {servo_home_target: undefined}, {device_connected: false},
    {serial: 'SIM-SHARPA-RIGHT'}, {serial: 'AUTO-USB'}, {serial: ''}, {running_simulated: true}, {demo_simulated: true},
    {frame: {simulated: true}}, {mode: 'sim-teleop', running: true}, {hand: ''}, {robot: 'other'},
  ]) {
    await ui.update({...hardware, ...blocked});
    assert.equal(ui.home.disabled, true, JSON.stringify(blocked));
    await ui.click();
  }
  await ui.update(hardware);
  await ui.update(new Error('离线'));
  assert.equal(ui.home.disabled, true);
  await ui.click();
  assert.deepEqual(ui.posts, []);
});

test('双端操作在中英文下描述真机与卸力，只有确认后才按快照发令', async () => {
  for (const robot of ['sharpa', 'wuji']) {
    const ui = await panel();
    await ui.update({...hardware, robot});
    assert.match(ui.home.textContent, /双端伺服回零/);
    await ui.click();
    assert.equal(ui.posts.length, 0);
    assert.match(ui.confirmations[0], robot === 'sharpa' ? /Sharpa WaveSE/ : /WujiHand2/);
    assert.match(ui.confirmations[0], /失能.*卸力/);
    ui.setLang('en');
    assert.match(ui.home.textContent, /Dual/i);
    ui.accept = true;
    await ui.click();
    assert.match(ui.confirmations[1], /disable.*release torque/i);
    assert.deepEqual(ui.posts, [{url: '/api/v1/sharpa', payload: {
      action: 'servo_home', target: 'dual', execute: true,
      robot, hand: 'right', serial: 'TEST-SN', glove_model: '16dof', glove_port: 'mock', pid: null,
    }}]);
  }
});

test('未连接灵巧手时仍可单独回零手套，不弹双端确认', async () => {
  const ui = await panel();
  await ui.update({...hardware, device_connected: false, serial: '', servo_home_target: 'glove'});
  assert.match(ui.home.textContent, /手套伺服回零/);
  await ui.click();
  assert.deepEqual(ui.confirmations, []);
  assert.deepEqual(ui.posts[0].payload, {
    action: 'servo_home', target: 'glove', execute: true,
    robot: 'sharpa', hand: 'right', serial: '', glove_model: '16dof',
  });
  await ui.update({...hardware, running: true, running_simulated: true, mode: 'sim-teleop',
    serial: 'SIM-SHARPA-RIGHT', servo_home_target: 'glove'});
  await ui.click();
  assert.equal(ui.posts[1].payload.target, 'glove');
  assert.deepEqual(ui.confirmations, []);
});

test('只有服务明确确认未使能的预检失败才不追加失能未确认', async () => {
  const alarm = 'Sharpa启动预检未通过，本次未使能或回零，Sharpa SDK报告报警: code=1281(0x0501), joints=[3]，J3 拇指掌指侧摆 22.74°（模型范围 -20.00° 至 20.00°）';
  assert.match(translateBackendText(alarm, 'en'), /preflight.*0x0501.*J3.*MCP.*22\.74°/i);
  for (const confirmed of [true, false]) {
    const ui = await panel();
    ui.accept = true;
    ui.reject = {error:'Sharpa启动预检未通过，本次未使能或回零，0x0501 J3', preflight_rejected:confirmed};
    await ui.update(hardware);
    await ui.click();
    assert.match(ui.message.textContent, /0x0501 J3/);
    assert.equal(ui.message.textContent.includes('失能和手套卸力未确认'), !confirmed);
  }
});

test('回零请求和后台忙碌期间防止重复请求，按钮与 Esc 仍可急停', async () => {
  const ui = await panel();
  ui.accept = ui.hold = true;
  await ui.update(hardware);
  const pending = ui.click();
  assert.equal(ui.home.disabled, true);
  assert.equal(ui.tab.disabled, true);
  assert.equal(ui.stop.disabled, false);
  await ui.update(hardware);
  await ui.click();
  await ui.stop.handlers.click();
  ui.release();
  await pending;
  await ui.update({...hardware, servo_home_busy: true, servo_home_target: 'blocked'});
  assert.equal(ui.home.disabled, true);
  assert.equal(ui.tab.disabled, true);
  assert.equal(ui.stop.disabled, false);
  await ui.click();
  ui.escape();
  assert.deepEqual(ui.posts.map(p => p.payload.action), ['servo_home', 'stop', 'stop']);
  assert.ok(ui.posts.slice(1).every(p => p.payload.emergency === true));
});

test('遥操急停按钮与 Esc 明确请求强停，停止录制仍走普通停止', async () => {
  const ui = await panel();
  await ui.update({...hardware, running: true, active_output: 'mock.jsonl'});
  await ui.stop.handlers.click();
  ui.escape();
  await ui.record.handlers.click();
  assert.deepEqual(ui.posts.map(p => p.payload), [
    {action: 'stop', emergency: true}, {action: 'stop', emergency: true}, {action: 'stop'},
  ]);
});

test('回零请求失联后需要收到有效状态才能再次操作', async () => {
  const ui = await panel();
  ui.accept = ui.fail = true;
  await ui.update(hardware);
  await ui.click();
  assert.equal(ui.home.disabled, true);
  assert.equal(ui.stop.disabled, false);
  await ui.click();
  assert.equal(ui.posts.length, 1);
  await ui.update(hardware);
  assert.equal(ui.home.disabled, false);
});

test('回零完成、取消与设备变化的后台提示有英文翻译', () => {
  for (const message of [
    '回零目标已变化或尚未就绪，请核对当前连接后重试', '双端回零已取消或会话已变化',
    '双端伺服回零完成，灵巧手已失能，手套已卸力', '已停止仿真并执行手套回零',
    '双端回零超时。灵巧手失能和手套卸力未确认，请立即现场检查',
    '进程异常退出 (-9)。灵巧手失能和手套卸力未确认，请立即现场检查',
    '手动伺服回零完成：16/16 轴已归零并卸力（1.22s）', '手套已在零位附近（16/16 轴在线），已确认卸力',
  ]) {
    assert.doesNotMatch(translateBackendText(message, 'en'), /[\u4e00-\u9fff]/);
    assert.equal(translateBackendText(message, 'zh'), message);
  }
});

test('双端结束仅在服务确认成功后显示灵巧手失能、手套卸力', async () => {
  const ui = await panel();
  ui.accept = true;
  await ui.update(hardware);
  ui.result = {ok: true, mode: 'dual', message: '双端伺服回零完成，灵巧手已失能，手套已卸力'};
  await ui.click();
  assert.match(ui.message.textContent, /灵巧手已失能，手套已卸力/);
  ui.result = {...ui.result, ok: false};
  await ui.click();
  assert.doesNotMatch(ui.message.textContent, /回零完成/);
  assert.match(ui.message.textContent, /失能和手套卸力未确认/);
});
