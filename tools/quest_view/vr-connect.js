import {onLangChange, t, translateBackendText} from './i18n.mjs';

const connectBtn = document.querySelector('#connect-vr');
const modal = document.querySelector('#vr-connect-modal');
const closeBtn = document.querySelector('#vr-modal-close');
const sceneBadge = document.querySelector('#vr-scene-badge');
const switchTabletopBtn = document.querySelector('#vr-switch-tabletop');
const trackingBadge = document.querySelector('#vr-tracking-badge');
const usbStatusText = document.querySelector('#vr-usb-status');
const usbConnectBtn = document.querySelector('#vr-usb-connect');
const usbRefreshBtn = document.querySelector('#vr-usb-refresh');
const adbInstallBox = document.querySelector('#vr-adb-install-box');
const adbInstallCopy = document.querySelector('#vr-adb-install-copy');
const wifiAdbRow = document.querySelector('#vr-wifi-adb-row');
const wifiAdbEnableBtn = document.querySelector('#vr-wifi-adb-enable');
const wifiAdbHostInput = document.querySelector('#vr-wifi-adb-host');
const wifiAdbConnectBtn = document.querySelector('#vr-wifi-adb-connect');
const lanList = document.querySelector('#vr-lan-list');
const lanEmpty = document.querySelector('#vr-lan-empty');
const modalMsg = document.querySelector('#vr-modal-msg');

let modalPollTimer = 0;
let modalBusy = false;
let latestControl = null;
let latestVrStatus = null;
let isHeadsetBrowser = false;

const isLocalHost = ['localhost', '127.0.0.1'].includes(window.location.hostname);

function setMsg(text, kind = 'info') {
  if (!modalMsg) return;
  modalMsg.textContent = text || '';
  modalMsg.dataset.kind = kind;
}

async function copyText(text, btn, restoreKey) {
  try {
    await navigator.clipboard.writeText(text);
  } catch {
    const ta = document.createElement('textarea');
    ta.value = text;
    ta.style.position = 'fixed';
    ta.style.opacity = '0';
    document.body.append(ta);
    ta.select();
    document.execCommand('copy');
    ta.remove();
  }
  if (btn) {
    btn.textContent = t('vr.copied');
    btn.disabled = true;
    setTimeout(() => {
      btn.textContent = t(restoreKey);
      btn.disabled = false;
    }, 1200);
  }
}

export function setHeadsetBrowserMode(xrSupported) {
  isHeadsetBrowser = Boolean(xrSupported);
  if (connectBtn) {
    connectBtn.hidden = isHeadsetBrowser || !isLocalHost;
  }
}

export function updateVrButtonState(controlState) {
  latestControl = controlState;
  if (!connectBtn) return;
  if (isHeadsetBrowser || !isLocalHost) {
    connectBtn.hidden = true;
    return;
  }
  connectBtn.hidden = false;
  if (controlState?.vr_tracking) {
    connectBtn.dataset.vrState = 'tracking';
    connectBtn.textContent = t('wrist.vr_tracking');
  } else if (controlState?.vr_connected) {
    connectBtn.dataset.vrState = 'connected';
    connectBtn.textContent = t('wrist.vr_connected');
  } else {
    connectBtn.dataset.vrState = 'idle';
    connectBtn.textContent = t('wrist.connect_vr');
  }
  if (modal?.open) {
    renderSceneBanner();
  }
}

function renderSceneBanner() {
  if (!sceneBadge || !switchTabletopBtn) return;
  const fixedWrist = Boolean(latestVrStatus?.fixed_wrist ?? latestControl?.fixed_wrist);
  if (fixedWrist) {
    sceneBadge.textContent = t('vr.scene_fixed');
    sceneBadge.dataset.ok = 'no';
    switchTabletopBtn.hidden = false;
    switchTabletopBtn.disabled = modalBusy;
  } else {
    sceneBadge.textContent = t('vr.scene_ready');
    sceneBadge.dataset.ok = 'yes';
    switchTabletopBtn.hidden = true;
  }
}

function renderVrStatus(st) {
  latestVrStatus = st;
  renderSceneBanner();
  if (trackingBadge) {
    if (st.wrist_tracking) {
      trackingBadge.textContent = t('vr.tracking_prefix', {
        status: translateBackendText(st.wrist_status || '右腕跟踪中'),
      });
      trackingBadge.dataset.state = 'tracking';
    } else if (st.wrist_connected) {
      trackingBadge.textContent = t('vr.tracking_prefix', {
        status: translateBackendText(st.wrist_status || '右腕已连接'),
      });
      trackingBadge.dataset.state = 'connected';
    } else {
      trackingBadge.textContent = t('vr.tracking_prefix', {
        status: translateBackendText(st.wrist_status || '等待头显接入'),
      });
      trackingBadge.dataset.state = 'idle';
    }
  }

  const adbDevs = Array.isArray(st.adb_devices) ? st.adb_devices : [];
  const usbRaw = Array.isArray(st.usb_quest_devices) ? st.usb_quest_devices : [];
  const readyDev = adbDevs.find(d => d.state === 'device');
  const unauthDev = adbDevs.find(d => d.state === 'unauthorized');

  if (adbInstallBox) adbInstallBox.hidden = Boolean(st.adb_available);
  if (wifiAdbRow) wifiAdbRow.hidden = !st.adb_available;

  if (usbStatusText) {
    if (!st.adb_available) {
      usbStatusText.textContent = usbRaw.length
        ? t('vr.usb_no_adb_with_dev', {product: usbRaw[0].product || 'Meta Quest'})
        : t('vr.usb_no_adb');
      usbStatusText.dataset.ready = 'no';
    } else if (readyDev) {
      const tag = readyDev.model ? `${readyDev.model} · ` : '';
      usbStatusText.textContent = t('vr.usb_ready', {
        tag,
        serial: readyDev.serial,
        transport: readyDev.transport,
      });
      usbStatusText.dataset.ready = 'yes';
    } else if (unauthDev) {
      usbStatusText.textContent = t('vr.usb_unauth', {serial: unauthDev.serial});
      usbStatusText.dataset.ready = 'warn';
    } else if (usbRaw.length) {
      usbStatusText.textContent = t('vr.usb_not_ready', {product: usbRaw[0].product || 'Quest'});
      usbStatusText.dataset.ready = 'warn';
    } else {
      usbStatusText.textContent = t('vr.usb_none');
      usbStatusText.dataset.ready = 'no';
    }
  }
  if (usbConnectBtn) {
    usbConnectBtn.disabled = modalBusy || !st.adb_available;
  }
  if (wifiAdbEnableBtn) {
    const hasUsbReady = adbDevs.some(d => d.state === 'device' && !d.is_wifi);
    wifiAdbEnableBtn.disabled = modalBusy || !hasUsbReady;
  }
  if (wifiAdbConnectBtn) {
    wifiAdbConnectBtn.disabled = modalBusy || !st.adb_available;
  }

  if (lanList && lanEmpty) {
    const urls = (Array.isArray(st.lan_urls) ? st.lan_urls : []).filter(u => u.url);
    lanList.replaceChildren();
    if (!st.https_active || urls.length === 0) {
      lanEmpty.hidden = false;
      lanEmpty.textContent = st.https_error
        ? t('vr.lan_err', {err: translateBackendText(st.https_error)})
        : t('vr.lan_none');
    } else {
      lanEmpty.hidden = true;
      for (const item of urls) {
        const row = document.createElement('div');
        row.className = 'vr-url-row';
        const tag = document.createElement('span');
        tag.className = 'vr-url-tag';
        tag.textContent = `${translateBackendText(item.kind)} (${item.iface})`;
        const code = document.createElement('code');
        code.className = 'vr-url-code';
        code.textContent = item.url;
        const copyBtn = document.createElement('button');
        copyBtn.type = 'button';
        copyBtn.className = 'vr-btn-secondary';
        copyBtn.textContent = t('vr.copy_url');
        copyBtn.addEventListener('click', () => copyText(item.url, copyBtn, 'vr.copy_url'));
        row.append(tag, code, copyBtn);
        lanList.append(row);
      }
    }
  }
}

onLangChange(() => {
  if (latestControl) updateVrButtonState(latestControl);
  if (latestVrStatus) renderVrStatus(latestVrStatus);
});

async function fetchVrStatus() {
  try {
    const resp = await fetch('/api/v1/vr/status', {signal: AbortSignal.timeout(4500)});
    if (!resp.ok) throw new Error(String(resp.status));
    renderVrStatus(await resp.json());
  } catch {
    if (usbStatusText) usbStatusText.textContent = t('vr.refreshing');
  }
}

function scheduleModalPoll() {
  clearTimeout(modalPollTimer);
  if (!modal?.open) return;
  modalPollTimer = setTimeout(async () => {
    if (!modal?.open) return;
    await fetchVrStatus();
    scheduleModalPoll();
  }, 1800);
}

async function postVrConnect(payload) {
  modalBusy = true;
  if (usbConnectBtn) usbConnectBtn.disabled = true;
  if (wifiAdbConnectBtn) wifiAdbConnectBtn.disabled = true;
  if (wifiAdbEnableBtn) wifiAdbEnableBtn.disabled = true;
  setMsg(t('vr.connecting'), 'info');
  try {
    const resp = await fetch('/api/v1/vr/connect', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
      signal: AbortSignal.timeout(12000),
    });
    const data = await resp.json().catch(() => ({ok: false, message: t('vr.req_failed', {status: resp.status})}));
    const rawMsg = data.message ? translateBackendText(data.message) : '';
    setMsg(rawMsg || t(data.ok ? 'vr.connect_started' : 'vr.connect_failed'), data.ok ? 'ok' : 'err');
    if (data.target && wifiAdbHostInput && !wifiAdbHostInput.value) {
      wifiAdbHostInput.value = data.target;
    }
    await fetchVrStatus();
  } catch {
    setMsg(t('vr.req_timeout'), 'err');
  } finally {
    modalBusy = false;
    if (latestVrStatus) renderVrStatus(latestVrStatus);
  }
}

if (connectBtn && modal) {
  connectBtn.hidden = !isLocalHost;
  connectBtn.addEventListener('click', () => {
    setMsg('');
    if (typeof modal.showModal === 'function') modal.showModal();
    else modal.setAttribute('open', '');
    fetchVrStatus().then(scheduleModalPoll);
  });

  const closeModal = () => {
    clearTimeout(modalPollTimer);
    if (typeof modal.close === 'function' && modal.open) modal.close();
    else modal.removeAttribute('open');
  };

  closeBtn?.addEventListener('click', closeModal);
  modal.addEventListener('close', () => clearTimeout(modalPollTimer));
  modal.addEventListener('click', event => {
    if (event.target === modal) closeModal();
  });

  switchTabletopBtn?.addEventListener('click', async () => {
    modalBusy = true;
    switchTabletopBtn.disabled = true;
    setMsg(t('vr.switching_to_tabletop'), 'info');
    try {
      const resp = await fetch('/api/v1/control', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action: 'switch_task', task: 'tabletop'}),
        signal: AbortSignal.timeout(3000),
      });
      if (!resp.ok) throw new Error(String(resp.status));
      setMsg(t('vr.switched_to_tabletop'), 'ok');
    } catch {
      modalBusy = false;
      switchTabletopBtn.disabled = false;
      setMsg(t('vr.switch_failed'), 'err');
    }
  });

  usbRefreshBtn?.addEventListener('click', () => {
    setMsg(t('vr.rescanning'), 'info');
    fetchVrStatus().then(() => setMsg(t('vr.rescanned'), 'info'));
  });

  usbConnectBtn?.addEventListener('click', () => {
    const isLocal = Boolean(latestVrStatus?.fixed_wrist ?? latestControl?.fixed_wrist);
    postVrConnect({mode: 'usb', switch_to_tabletop: isLocal});
  });

  wifiAdbEnableBtn?.addEventListener('click', () => {
    postVrConnect({mode: 'enable_adb_wifi'});
  });

  wifiAdbConnectBtn?.addEventListener('click', () => {
    const isLocal = Boolean(latestVrStatus?.fixed_wrist ?? latestControl?.fixed_wrist);
    postVrConnect({
      mode: 'adb_wifi',
      host: wifiAdbHostInput?.value || '',
      switch_to_tabletop: isLocal,
    });
  });

  adbInstallCopy?.addEventListener('click', () => {
    copyText('sudo apt update && sudo apt install -y adb', adbInstallCopy, 'vr.copy_cmd');
  });
}
