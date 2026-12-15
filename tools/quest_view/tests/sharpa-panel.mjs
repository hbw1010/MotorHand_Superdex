import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {t, translateBackendText, translateDemoStage} from '../i18n.mjs';

export const html = readFileSync(new URL('../../ve33_sharpa.html', import.meta.url), 'utf8');
const script = readFileSync(new URL('../../ve33_sharpa.js', import.meta.url), 'utf8')
  .replace(/^import \{[^}]*\} from '[^']+';/gm, '');
// 运行真实控制脚本，网络、时钟调度和 DOM 事件全部隔离。
export async function panel(initialState) {
  const posts = [], confirmations = [], elements = new Map();
  let lang = 'zh', onLanguage, nextPoll, state = initialState, release;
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
    realDemo: element('#sharpa-btn-demo-real'), virtualPanel: element('#sharpa-virtual-input'),
    stopDemo: element('#sharpa-btn-demo-stop'),
    demoNotice: element('#sharpa-demo-notice'), simStart: element('#sharpa-start-sim'),
    realStart: element('#sharpa-start-real'),
    index: element('#sharpa-virtual-index'), grip: element('#sharpa-virtual-grip'), restore: element('#sharpa-virtual-restore'),
    homeHold: element('#sharpa-btn-demo-home-takeover'), homeStop: element('#sharpa-btn-demo-home-stop'),
    heading: element('#sharpa-joints-heading'), discover: element('#sharpa-discover'),
    takeover: element('#sharpa-takeover-toggle'), badge: element('#sharpa-status-text'),
    handover: element('#sharpa-handover'), demo: element('#sharpa-btn-demo'),
    space() { return window.handlers.keydown({code: 'Space', target: {tagName: 'BODY'}, preventDefault() {}}); },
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
    getLang: () => lang, initLangToggle() {}, onLangChange(fn) { onLanguage = fn; },
    loadSavedViewMode: () => 'table', t: (key, vars) => t(key, vars, lang),
    translateBackendText: text => translateBackendText(text, lang),
    translateDemoStage: text => translateDemoStage(text, lang), AbortSignal,
    setTimeout(fn) { nextPoll = fn; },
    confirm(message) { confirmations.push(message); return Boolean(api.accept); },
    async fetch(url, options) {
      if (options.method !== 'POST') {
        if (state instanceof Error) throw state;
        return {ok: true, json: async () => ({sharpa: state})};
      }
      const payload = JSON.parse(options.body);
      posts.push({url, payload});
      if (payload.action === 'servo_home' || payload.action === 'set_takeover') {
        if (api.reject) return {ok:false, status:400, json:async () => ({status:state, ...api.reject})};
        if (api.fail) throw new Error('通信中断');
        if (api.hold) await new Promise(resolve => { release = resolve; });
      }
      const status = payload.action === 'stop' ? api.stoppedState || state : api.replyState || state;
      return {ok: true, json: async () => ({ok: true, status, result: api.result})};
    },
  });
  await new Promise(resolve => setImmediate(resolve));
  return api;
}
