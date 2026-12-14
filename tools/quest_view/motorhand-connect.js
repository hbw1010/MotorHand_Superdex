import {onLangChange, t, translateBackendText} from './i18n.mjs';

const headerBtn = document.querySelector('#connect-motorhand');
const inlineBtn = document.querySelector('#g4-connect-btn');
const modal = document.querySelector('#mh-connect-modal');
const closeBtn = document.querySelector('#mh-modal-close');
const stateBadge = document.querySelector('#mh-state-badge');
const portBadge = document.querySelector('#mh-port-badge');
const portSelect = document.querySelector('#mh-port-select');
const refreshBtn = document.querySelector('#mh-port-refresh');
const connectActionBtn = document.querySelector('#mh-port-connect');
const disconnectActionBtn = document.querySelector('#mh-port-disconnect');
const modalMsg = document.querySelector('#mh-modal-msg');
const commandMessage = document.querySelector('#command-message');

const isLocalHost = ['localhost', '127.0.0.1'].includes(window.location.hostname);

let busy = false;
let latestControl = null;
let latestPorts = [];

function setMsg(text, kind = 'info') {
  if (!modalMsg) return;
  modalMsg.textContent = text || '';
  modalMsg.dataset.kind = kind;
}

function shortPort(port) {
  if (!port) return '';
  return String(port).replace(/^\/dev\//, '');
}

export function updateMotorHandButtonState(state) {
  latestControl = state;
  const dof = state?.dof ?? 16;
  const online = Number(state?.online ?? 0);
  const demo = Boolean(state?.demo);
  const transportOnline = Boolean(state?.transport_online);
  const currentPort = state?.current_port || (!demo && state?.device && state.device !== '演示' ? state.device : '');

  let mhState = 'idle';
  let headerText = t('mh.connect_btn');
  let inlineText = t('mh.connect_btn');
  if (!demo && transportOnline && online > 0) {
    mhState = 'connected';
    headerText = t('mh.connected_btn', {online, dof});
    inlineText = t('mh.reconnect_btn');
  } else if (!demo && transportOnline) {
    mhState = 'waiting';
    headerText = t('mh.waiting_btn', {online, dof});
    inlineText = t('mh.reconnect_btn');
  } else if (currentPort) {
    mhState = 'offline';
    headerText = t('mh.disconnected_btn');
    inlineText = t('mh.reconnect_btn');
  }

  if (headerBtn) {
    headerBtn.hidden = !isLocalHost;
    headerBtn.dataset.mhState = mhState;
    headerBtn.textContent = headerText;
    headerBtn.title = currentPort ? `${headerText} (${currentPort})` : headerText;
  }
  if (inlineBtn) {
    inlineBtn.hidden = !isLocalHost;
    inlineBtn.dataset.mhState = mhState;
    inlineBtn.textContent = inlineText;
    inlineBtn.disabled = busy || Boolean(state?.calibrating) || Boolean(state?.homing);
  }
  if (modal?.open) {
    renderModalBadges();
  }
}

function renderModalBadges() {
  const s = latestControl;
  const dof = s?.dof ?? 16;
  const online = Number(s?.online ?? 0);
  const demo = Boolean(s?.demo);
  const transportOnline = Boolean(s?.transport_online);
  const curPort = s?.current_port || (!demo && s?.device && s.device !== '演示' ? s.device : '');

  if (stateBadge) {
    if (!demo && transportOnline && online > 0) {
      stateBadge.textContent = t('mh.badge_connected', {online, dof});
      stateBadge.dataset.ok = 'yes';
    } else if (!demo && transportOnline) {
      stateBadge.textContent = t('mh.badge_waiting', {online, dof});
      stateBadge.dataset.ok = 'no';
    } else if (demo) {
      stateBadge.textContent = t('mh.badge_demo');
      stateBadge.dataset.ok = '';
    } else {
      stateBadge.textContent = t('mh.badge_disconnected');
      stateBadge.dataset.ok = 'no';
    }
  }
  if (portBadge) {
    portBadge.textContent = curPort
      ? t('mh.port_current', {port: curPort})
      : t('mh.port_none');
  }
  if (disconnectActionBtn) {
    disconnectActionBtn.disabled = busy || !curPort;
  }
}

function renderPortOptions(ports, currentPort) {
  latestPorts = Array.isArray(ports) ? ports : [];
  if (!portSelect) return;
  const prev = portSelect.value;
  portSelect.replaceChildren();
  if (!latestPorts.length) {
    portSelect.append(new Option(t('mh.no_ports'), ''));
    if (connectActionBtn) connectActionBtn.disabled = true;
    return;
  }
  for (const item of latestPorts) {
    const perm = item.rw ? '' : ` [${t('mh.no_perm')}]`;
    const tag = item.label && item.label !== shortPort(item.path)
      ? `${item.path} (${item.label})${perm}`
      : `${item.path}${perm}`;
    const opt = new Option(tag, item.path);
    opt.disabled = !item.rw;
    portSelect.append(opt);
  }
  const preferred = (currentPort && latestPorts.some(p => p.path === currentPort && p.rw))
    ? currentPort
    : (prev && latestPorts.some(p => p.path === prev && p.rw))
      ? prev
      : (latestPorts.find(p => p.rw)?.path || '');
  if (preferred) portSelect.value = preferred;
  if (connectActionBtn) connectActionBtn.disabled = busy || !portSelect.value;
}

async function refreshPorts() {
  if (!isLocalHost) return null;
  try {
    const resp = await fetch('/api/v1/motorhand/ports', {signal: AbortSignal.timeout(2500)});
    if (!resp.ok) throw Error(resp.status);
    const data = await resp.json();
    renderPortOptions(data.ports, data.current_port);
    renderModalBadges();
    return data;
  } catch (err) {
    setMsg(t('mh.scan_failed', {err: err.message || err}), 'err');
    return null;
  }
}

async function doConnect(port, {fromInline = false} = {}) {
  if (busy) return false;
  busy = true;
  if (connectActionBtn) connectActionBtn.disabled = true;
  if (disconnectActionBtn) disconnectActionBtn.disabled = true;
  if (inlineBtn) inlineBtn.disabled = true;
  setMsg(t('mh.connecting', {port: port === 'auto' ? 'auto' : port}), 'info');
  try {
    const resp = await fetch('/api/v1/motorhand/connect', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action: 'connect', port}),
      signal: AbortSignal.timeout(5000),
    });
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok || !data.ok) {
      const errText = data.error ? translateBackendText(data.error) : t('mh.connect_failed', {err: resp.status});
      setMsg(errText, 'err');
      if (fromInline && commandMessage) commandMessage.textContent = errText;
      if (data.ports) renderPortOptions(data.ports, data.port || '');
      return false;
    }
    const okText = t('mh.connected_msg', {port: data.port || port});
    setMsg(okText, 'ok');
    if (fromInline && commandMessage) commandMessage.textContent = okText;
    if (data.ports) renderPortOptions(data.ports, data.port || '');
    return true;
  } catch (err) {
    const errText = t('mh.connect_failed', {err: err.message || err});
    setMsg(errText, 'err');
    if (fromInline && commandMessage) commandMessage.textContent = errText;
    return false;
  } finally {
    busy = false;
    if (connectActionBtn && portSelect) connectActionBtn.disabled = !portSelect.value;
    if (inlineBtn) inlineBtn.disabled = false;
    renderModalBadges();
  }
}

async function doDisconnect() {
  if (busy) return;
  busy = true;
  if (connectActionBtn) connectActionBtn.disabled = true;
  if (disconnectActionBtn) disconnectActionBtn.disabled = true;
  setMsg(t('mh.disconnecting'), 'info');
  try {
    const resp = await fetch('/api/v1/motorhand/connect', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action: 'disconnect'}),
      signal: AbortSignal.timeout(5000),
    });
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok || !data.ok) {
      setMsg(data.error ? translateBackendText(data.error) : t('mh.disconnect_failed'), 'err');
      return;
    }
    setMsg(t('mh.disconnected_msg'), 'ok');
    if (data.ports) renderPortOptions(data.ports, '');
  } catch (err) {
    setMsg(t('mh.connect_failed', {err: err.message || err}), 'err');
  } finally {
    busy = false;
    if (connectActionBtn && portSelect) connectActionBtn.disabled = !portSelect.value;
    renderModalBadges();
  }
}

async function openModal() {
  if (!modal) return;
  setMsg('');
  renderModalBadges();
  if (!modal.open) modal.showModal();
  await refreshPorts();
}

if (headerBtn) {
  headerBtn.hidden = !isLocalHost;
  headerBtn.addEventListener('click', openModal);
}
if (inlineBtn) {
  inlineBtn.hidden = !isLocalHost;
  inlineBtn.addEventListener('click', async () => {
    const info = await refreshPorts();
    const rwPorts = (info?.ports || []).filter(p => p.rw);
    if (rwPorts.length === 1 && info?.hot_connect_supported !== false) {
      await doConnect(rwPorts[0].path, {fromInline: true});
    } else {
      await openModal();
    }
  });
}
if (closeBtn) closeBtn.addEventListener('click', () => modal?.close());
if (modal) {
  modal.addEventListener('click', event => {
    if (event.target === modal) modal.close();
  });
}
if (refreshBtn) refreshBtn.addEventListener('click', () => refreshPorts());
if (connectActionBtn) {
  connectActionBtn.addEventListener('click', () => {
    if (!portSelect?.value) return;
    doConnect(portSelect.value);
  });
}
if (disconnectActionBtn) disconnectActionBtn.addEventListener('click', () => doDisconnect());

onLangChange(() => {
  if (latestControl) updateMotorHandButtonState(latestControl);
  if (modal?.open) {
    renderPortOptions(latestPorts, latestControl?.current_port || '');
    renderModalBadges();
  }
});
