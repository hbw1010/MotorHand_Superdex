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

async function copyText(text, btn) {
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
    const orig = btn.textContent;
    btn.textContent = '已复制 ✓';
    btn.disabled = true;
    setTimeout(() => {
      btn.textContent = orig;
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
    connectBtn.textContent = 'VR 已连接 · 跟踪中';
  } else if (controlState?.vr_connected) {
    connectBtn.dataset.vrState = 'connected';
    connectBtn.textContent = 'VR 已连接 · 待对齐';
  } else {
    connectBtn.dataset.vrState = 'idle';
    connectBtn.textContent = '连接 VR';
  }
  if (modal?.open) {
    renderSceneBanner();
  }
}

function renderSceneBanner() {
  if (!sceneBadge || !switchTabletopBtn) return;
  const fixedWrist = Boolean(latestVrStatus?.fixed_wrist ?? latestControl?.fixed_wrist);
  if (fixedWrist) {
    sceneBadge.textContent = '当前场景：固定腕部抓握（VR 需切至「VR 桌面多物体」）';
    sceneBadge.dataset.ok = 'no';
    switchTabletopBtn.hidden = false;
    switchTabletopBtn.disabled = modalBusy;
  } else {
    sceneBadge.textContent = '当前场景：VR 桌面多物体（已就绪）';
    sceneBadge.dataset.ok = 'yes';
    switchTabletopBtn.hidden = true;
  }
}

function renderVrStatus(st) {
  latestVrStatus = st;
  renderSceneBanner();
  if (trackingBadge) {
    if (st.wrist_tracking) {
      trackingBadge.textContent = `头显状态：${st.wrist_status || '右腕跟踪中'}`;
      trackingBadge.dataset.state = 'tracking';
    } else if (st.wrist_connected) {
      trackingBadge.textContent = `头显状态：${st.wrist_status || '右腕已连接'}`;
      trackingBadge.dataset.state = 'connected';
    } else {
      trackingBadge.textContent = `头显状态：${st.wrist_status || '等待头显接入'}`;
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
        ? `检测到 ${usbRaw[0].product || 'Meta Quest'} 已接入 USB，但本机尚未安装 adb（安装后即可一键拉起头显页面）。`
        : '本机尚未安装 adb（可按下方命令安装以启用 USB 一键直连，或直接使用方式二 Wi-Fi 无线直连）。';
      usbStatusText.dataset.ready = 'no';
    } else if (readyDev) {
      const tag = readyDev.model ? `${readyDev.model} · ` : '';
      usbStatusText.textContent = `已识别头显：${tag}${readyDev.serial}（${readyDev.transport} · 就绪）`;
      usbStatusText.dataset.ready = 'yes';
    } else if (unauthDev) {
      usbStatusText.textContent = `头显 ${unauthDev.serial} 未授权 USB 调试：请戴上头显点击「始终允许来自这台计算机」。`;
      usbStatusText.dataset.ready = 'warn';
    } else if (usbRaw.length) {
      usbStatusText.textContent = `检测到 ${usbRaw[0].product || 'Quest'} USB 连接，但 ADB 未就绪：请确认头显已开启开发者模式与 USB 调试。`;
      usbStatusText.dataset.ready = 'warn';
    } else {
      usbStatusText.textContent = 'ADB 已就绪，尚未检测到 Quest 设备：请插入 USB-C 数据线并在头显内允许「USB 调试」。';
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
        ? `局域网 HTTPS 未启用：${st.https_error}`
        : '未检测到可用的局域网 HTTPS 地址。';
    } else {
      lanEmpty.hidden = true;
      for (const item of urls) {
        const row = document.createElement('div');
        row.className = 'vr-url-row';
        const tag = document.createElement('span');
        tag.className = 'vr-url-tag';
        tag.textContent = `${item.kind} (${item.iface})`;
        const code = document.createElement('code');
        code.className = 'vr-url-code';
        code.textContent = item.url;
        const copyBtn = document.createElement('button');
        copyBtn.type = 'button';
        copyBtn.className = 'vr-btn-secondary';
        copyBtn.textContent = '复制地址';
        copyBtn.addEventListener('click', () => copyText(item.url, copyBtn));
        row.append(tag, code, copyBtn);
        lanList.append(row);
      }
    }
  }
}

async function fetchVrStatus() {
  try {
    const resp = await fetch('/api/v1/vr/status', {signal: AbortSignal.timeout(4500)});
    if (!resp.ok) throw new Error(String(resp.status));
    renderVrStatus(await resp.json());
  } catch {
    if (usbStatusText) usbStatusText.textContent = '正在刷新 VR 连接状态…';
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
  setMsg('正在连接 Quest 头显…', 'info');
  try {
    const resp = await fetch('/api/v1/vr/connect', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
      signal: AbortSignal.timeout(12000),
    });
    const data = await resp.json().catch(() => ({ok: false, message: `请求失败 (${resp.status})`}));
    setMsg(data.message || (data.ok ? '已发起连接' : '连接失败'), data.ok ? 'ok' : 'err');
    if (data.target && wifiAdbHostInput && !wifiAdbHostInput.value) {
      wifiAdbHostInput.value = data.target;
    }
    await fetchVrStatus();
  } catch {
    setMsg('请求超时或连接中断，请检查服务是否在线。', 'err');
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
    setMsg('正在切换到「VR 桌面多物体」场景…', 'info');
    try {
      const resp = await fetch('/api/v1/control', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action: 'switch_task', task: 'tabletop'}),
        signal: AbortSignal.timeout(3000),
      });
      if (!resp.ok) throw new Error(String(resp.status));
      setMsg('已触发切换至「VR 桌面多物体」，页面即将自动刷新…', 'ok');
    } catch {
      modalBusy = false;
      switchTabletopBtn.disabled = false;
      setMsg('切换场景失败，请直接点击顶部「VR 桌面多物体」标签。', 'err');
    }
  });

  usbRefreshBtn?.addEventListener('click', () => {
    setMsg('正在重新检测 USB / ADB 设备…', 'info');
    fetchVrStatus().then(() => setMsg('检测已刷新。', 'info'));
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
    copyText('sudo apt update && sudo apt install -y adb', adbInstallCopy);
  });
}
