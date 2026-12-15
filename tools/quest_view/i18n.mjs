/**
 * Shared EN/ZH internationalization module for SuperDex MotorHand WebUI
 * (Tabs 1–3, VR Connect modal, 3D WebGL diagnostic HUDs, and dynamic backend status strings).
 *
 * Defaults to English ('en') for presentation/demo clarity; users can click EN / 中
 * at any time to toggle between English and Chinese without reloading.
 */

export const LANG_STORAGE_KEY = 'superdex_lang';
export const LANG_EVENT = 'superdex:lang-change';
export const DEFAULT_LANG = 'en';

function normalizeLang(value) {
  const s = String(value || '').trim().toLowerCase();
  if (s === 'zh' || s === 'zh-cn' || s === 'cn') return 'zh';
  if (s === 'en' || s === 'en-us') return 'en';
  return null;
}

function readInitialLang() {
  if (typeof window !== 'undefined') {
    try {
      const q = new URLSearchParams(window.location.search).get('lang');
      const fromQuery = normalizeLang(q);
      if (fromQuery) {
        try {
          window.localStorage.setItem(LANG_STORAGE_KEY, fromQuery);
        } catch {
          // ignore storage restrictions
        }
        return fromQuery;
      }
    } catch {
      // ignore URL parsing issues
    }
    const fromWin = normalizeLang(window.__superdexLang);
    if (fromWin) return fromWin;
    try {
      const fromStorage = normalizeLang(window.localStorage.getItem(LANG_STORAGE_KEY));
      if (fromStorage) return fromStorage;
    } catch {
      // ignore storage restrictions
    }
  }
  return DEFAULT_LANG;
}

let currentLang = readInitialLang();
if (typeof window !== 'undefined') {
  window.__superdexLang = currentLang;
}

const listeners = new Set();

function notifyListeners(lang) {
  for (const fn of listeners) {
    try {
      fn(lang);
    } catch {
      // isolate listener errors
    }
  }
}

if (typeof window !== 'undefined') {
  window.addEventListener(LANG_EVENT, (event) => {
    const next = normalizeLang(event?.detail?.lang);
    if (!next || next === currentLang) return;
    currentLang = next;
    window.__superdexLang = next;
    notifyListeners(next);
  });
  window.addEventListener('storage', (event) => {
    if (event.key !== LANG_STORAGE_KEY) return;
    const next = normalizeLang(event.newValue) || DEFAULT_LANG;
    if (next === currentLang) return;
    currentLang = next;
    window.__superdexLang = next;
    notifyListeners(next);
  });
}

export function getLang() {
  return currentLang;
}

export function setLang(nextLang) {
  const norm = normalizeLang(nextLang) || DEFAULT_LANG;
  const changed = norm !== currentLang;
  currentLang = norm;
  if (typeof window !== 'undefined') {
    window.__superdexLang = norm;
    try {
      window.localStorage.setItem(LANG_STORAGE_KEY, norm);
    } catch {
      // ignore storage restrictions
    }
    if (changed) {
      window.dispatchEvent(new CustomEvent(LANG_EVENT, {detail: {lang: norm}}));
    }
  }
  if (changed) {
    notifyListeners(norm);
  }
  return currentLang;
}

export function toggleLang() {
  return setLang(currentLang === 'en' ? 'zh' : 'en');
}

export function onLangChange(listener) {
  if (typeof listener !== 'function') return () => {};
  listeners.add(listener);
  return () => listeners.delete(listener);
}

// ==================== Static UI Dictionary ====================

export const DICT = {
  en: {
    // Shared header & tabs
    'lang.toggle_title': 'Switch language (English / 中文)',
    'lang.toggle_aria': 'Switch language between English and Chinese',
    'nav.task_aria': 'Simulation task switcher',
    'tab.local_grasp': 'Fixed-Wrist Grasp',
    'tab.tabletop': 'VR Tabletop Tasks',
    'tab.sharpa_real': 'Real-Hand Force Feedback',
    'btn.servo_home': 'Manual Servo Home (2s)',
    'btn.servo_home_stop': 'Stop Homing',
    'btn.servo_home_running': 'Servo Homing (2s)…',
    'btn.servo_home_title': 'Smoothly servo the real glove back to calibrated zero over 2s in compliant current-limited mode, then release torque',

    // Page titles & headings (ve33_wrist.html)
    'wrist.page_title': 'SuperDex · MotorHand Force Diagnostics',
    'wrist.h1_default': 'Right Hand & 2×2 Cube',
    'wrist.h1_local_grasp': 'MotorHand {model} Local Grasp',
    'wrist.h1_tabletop': 'MotorHand {model} VR Tabletop Tasks',
    'wrist.h1_palm_test': 'MotorHand {model} Palm Test',
    'wrist.h1_cube': 'Right Hand & 2×2 Cube ({model})',
    'wrist.preview_aria': 'Real-time simulation and contact force viewport',
    'wrist.connect_vr': 'Connect VR',
    'mh.connect_btn': 'Connect MotorHand',
    'mh.reconnect_btn': 'Reconnect MotorHand',
    'mh.connected_btn': 'MotorHand ({online}/{dof})',
    'mh.connected_port_btn': 'MotorHand · {port}',
    'mh.waiting_btn': 'MotorHand Waiting ({online}/{dof})',
    'mh.disconnected_btn': 'MotorHand Disconnected',
    'mh.modal_aria': 'Connect MotorHand Exoskeleton',
    'mh.modal_title': 'Connect MotorHand (USB Serial)',
    'mh.badge_connected': 'MotorHand: Connected ({online}/{dof} axes)',
    'mh.badge_waiting': 'MotorHand: Port Open ({online}/{dof} axes)',
    'mh.badge_demo': 'MotorHand: Sim Demo Mode (No Hardware)',
    'mh.badge_disconnected': 'MotorHand: Disconnected',
    'mh.port_current': 'Port: {port}',
    'mh.port_none': 'Port: None',
    'mh.select_port_title': 'USB Serial Port',
    'mh.select_port_desc': 'Plug in the MotorHand Encos G4 USB cable and power on 24V, then select a port and click Connect.',
    'mh.no_ports': '(No USB serial ports detected)',
    'mh.no_perm': 'No r/w permission',
    'mh.refresh': 'Refresh',
    'mh.connect_action': 'Connect / Reconnect MotorHand',
    'mh.disconnect_action': 'Disconnect (Sim Preview)',
    'mh.connecting': 'Connecting MotorHand ({port})…',
    'mh.connected_msg': 'Connected MotorHand on {port}.',
    'mh.disconnecting': 'Disconnecting MotorHand serial port…',
    'mh.disconnected_msg': 'Disconnected MotorHand (switched to sim preview).',
    'mh.disconnect_failed': 'Disconnect failed.',
    'mh.scan_failed': 'Serial scan failed: {err}',
    'mh.connect_failed': 'Connect MotorHand failed: {err}',
    'wrist.vr_tracking': 'VR Connected · Tracking',
    'wrist.vr_connected': 'VR Connected · Align',
    'wrist.enter_xr': 'Enter VR Scene',
    'wrist.scene_task': 'Scene Task',
    'wrist.tabletop_aria': 'Tabletop task switcher',
    'wrist.midi_on': 'Audio: ON',
    'wrist.midi_off': 'Audio: OFF',
    'wrist.midi_idle': '♪ Press any key to play',
    'wrist.midi_playing': '♪ Playing: {notes}',
    'wrist.cube_mode': 'Cube Mode',
    'wrist.cube_fixed': 'Fixed Center',
    'wrist.cube_free': 'Free Grasp',
    'wrist.reset_scene': 'Reset Scene',
    'wrist.right_wrist': 'Right Wrist',
    'wrist.source_controller': 'Right Controller',
    'wrist.source_hand': 'Optical Hand Tracking',
    'wrist.show_diagnostics': 'Show Force Overlay Hand',
    'wrist.force_scale': 'Color Full Scale',
    'wrist.loading_model': 'Loading model…',
    'wrist.status_local_ready': 'Fixed-wrist scene ready.',
    'wrist.status_desktop_preview': 'Desktop preview connected. Click "Connect VR" in the top-right to connect a Meta Quest headset.',
    'wrist.status_palm_ready': 'Fixed wrist and palm ball ready.',
    'wrist.status_tabletop_ready': 'Tabletop scene ready.',
    'wrist.status_cube_ready': 'Hand and cube ready.',
    'wrist.status_entering_xr': 'Entering Quest immersive scene…',
    'wrist.status_xr_running': 'Immersive scene active',
    'wrist.status_xr_exited': 'Exited immersive scene.',
    'wrist.status_load_failed': 'Load failed: {err}',
    'wrist.err_incomplete_links': 'Incomplete model links',
    'wrist.xr_hint_html': 'In-headset left controller: <strong>Left Y</strong> = Toggle force feedback; <strong>Left Trigger</strong> = Align horizontal table; enter AR overlap calibration via "Start AR Overlap Calibration" below (<strong>Left Trigger / X</strong> to confirm &amp; save, <strong>Left Grip</strong> to reposition, <strong>Left Y</strong> to cancel).',

    // AR Overlap Calibration section
    'cal.section_aria': 'Controller 6DoF AR overlap calibration',
    'cal.title': 'AR Overlap Calibration (Start on Web · Confirm in Headset)',
    'cal.current_uncal': 'Current: Not Calibrated',
    'cal.current_prefix': 'Current: {badge}',
    'cal.badge_6dof': '6DoF Calibrated · Lever {offset}',
    'cal.badge_uncal': 'Not Calibrated · Offset {offset}',
    'cal.start': 'Start AR Overlap Calibration',
    'cal.cancel': 'Cancel Calibration',
    'cal.reset': 'Clear Calibration',
    'cal.status_idle': 'Click "Start AR Overlap Calibration" above to enter (no controller shortcut to prevent accidental triggers). In headset: Left Grip = reposition · Left Trigger / X = confirm & save · Left Y = cancel.',
    'cal.status_active': 'AR overlap calibrating: align your real right glove inside the virtual hand, then press [Left Trigger / X] to confirm & auto-save ([Left Grip] reposition, [Left Y] cancel).',
    'cal.warn_confirm_failed': 'Confirm failed: align real glove with virtual hand and keep right controller in view',
    'cal.warn_no_right_ctrl': 'No right controller 6DoF pose detected — ensure controller is awake and in view',

    // Local Grasp panel
    'grasp.section_aria': 'Local grasp settings',
    'grasp.object': 'Object',
    'grasp.none': 'None',
    'grasp.size': 'Size',
    'grasp.size_hint': 'Wireframe shows target size while dragging; solid shows active collider; release to apply.',
    'grasp.hardness': 'Hardness (1 = Rigid)',
    'grasp.rotation': 'Rotation',
    'grasp.clearance': 'Insufficient palm clearance — open hand to restore object.',

    // Interactive Demo Axes panel
    'demo.section_aria': 'Interactive multi-axis simulation control',
    'demo.title_default': 'Interactive Axis Sim Control (No Hardware)',
    'demo.title_16': 'Full 16-DOF Interactive Sim Control (incl. J13–J16 Abduction · No Hardware)',
    'demo.title_12': 'Full 12-DOF Interactive Sim Control (No Hardware)',
    'demo.mode_manual': 'Manual Axis Control',
    'demo.mode_auto': 'Auto Demo Waveform',
    'demo.preset_auto': 'Auto Demo',
    'demo.preset_open': 'Flat Zero',
    'demo.preset_fist': 'Fist',
    'demo.preset_spread_out': 'Splay Fingers',
    'demo.preset_spread_in': 'Close Fingers',
    'demo.preset_pinch_index': 'Index Pinch',
    'demo.preset_pinch_middle': 'Middle Pinch',

    // MotorHand G4 Console
    'g4.section_aria': 'MotorHand Web Console',
    'g4.heading': 'MotorHand Console',
    'g4.waiting_proc': 'Waiting for control process',
    'g4.enable': 'Enable Force Feedback',
    'g4.disable': 'Stop Force Feedback',
    'g4.align': 'Align Right Wrist',
    'g4.home': 'Auto Limit Homing',
    'g4.home_title': 'With the glove on its stand, gently push fingers to extended mechanical stops with low current to auto-zero',
    'g4.zero': 'Zero & Release',
    'g4.th_axis': 'Axis',
    'g4.th_motor': 'Model Motor',
    'g4.th_encoder': 'Encoder °',
    'g4.th_input': 'Input rad',
    'g4.th_input_title': 'Latest encoder angle converted and clamped to joint travel',
    'g4.th_frame_input': 'Frame Input rad',
    'g4.th_frame_input_title': 'Input angle actually driving this physics step',
    'g4.th_sim': 'Sim rad',
    'g4.th_err': 'Frame Err rad',
    'g4.th_err_title': 'Simulation angle minus input angle within the same physics frame',
    'g4.th_contact': 'Contact Proj N·m',
    'g4.th_contact_title': 'Simulated contact force projected to motor axis',
    'g4.th_pos': 'Pos Comp mN·m',
    'g4.th_pos_title': 'Position error compensation during aligned contact (10 mN·m / MIT unit)',
    'g4.th_nominal': 'Nominal mN·m',
    'g4.th_nominal_title': 'Filtered and clamped contact + position torque (10 mN·m / MIT unit)',
    'g4.th_sent': 'Sent mN·m',
    'g4.th_sent_title': 'Feedforward motor torque submitted via MIT command (10 mN·m / MIT unit)',
    'g4.th_current': 'Motor A',
    'g4.th_age': 'Age ms',
    'g4.th_state': 'State',
    'g4.mode_stale': 'Stale',
    'g4.mode_rearm': 'Safety Stopped',
    'g4.mode_homing': 'Servo Homing',
    'g4.mode_active': 'Active',
    'g4.mode_standby': 'Standby',
    'g4.mode_off': 'Off',
    'g4.interruption_tag': ' · {n} interruptions · Last: {reason}',
    'g4.handoff_tag': ' · {n} handoffs · Last overrun {ms} ms',
    'g4.cal_demo': 'Demo Mode · No Hardware Output',
    'g4.cal_homing': 'Auto Limit Homing…',
    'g4.cal_zeroing': 'Zeroing…',
    'g4.cal_error': 'Zero/Home Failed · {err}',
    'g4.cal_done': 'Zeroed',
    'g4.cal_pending': 'Not Zeroed',
    'g4.tracks_stale': 'Waiting for fresh control snapshot · Last sample {ms} ms ago',
    'g4.tracks_axes_demo': '{online}/{dof} axes demo',
    'g4.tracks_axes_online': '{online}/{dof} axes online',
    'g4.tracks_sample': 'Sample {ms} ms',
    'g4.tracks_sim_use': 'Sim {ms} ms',
    'g4.tracks_contact': 'Contact {ms} ms',
    'g4.tracks_pose': 'Pose {ms} ms',
    'g4.tracks_max_err': 'Max Err {err} rad',
    'g4.conn_lost': 'Web control connection lost',
    'g4.cmd_failed': 'Command failed to submit — check connection and retry.',
    'g4.scene_reset_done': 'Scene reset',
    'g4.switching_tabletop': 'Switching to "{label}"…',
    'g4.switched_tabletop': 'Switched to "{label}"',
    'g4.switching_task': 'Switching to "{label}" (glove stays online & zeroed)…',
    'g4.loading_scene': 'Loading new scene, please wait…',
    'g4.switching_model_rebuild': 'Switching hand model and rebuilding scene, please wait…',
    'g4.switching_model': 'Switching hand model to {label}…',
    'g4.model_switch_failed': 'Hand model switch failed, please retry.',
    'g4.confirm_zero': 'This will disable hardware torque and re-record zero. Please keep the glove in the reference pose.',
    'g4.confirm_home': 'This will gently push fingers with low torque to the extended mechanical stops and auto-save zero.\n\nEnsure the glove is on its stand (NEVER wear it on your hand)!',

    // VR Connect Modal
    'vr.modal_aria': 'Connect Meta Quest VR Headset',
    'vr.modal_title': 'Connect VR Headset (Meta Quest 3 / 3S)',
    'vr.close_aria': 'Close',
    'vr.checking_scene': 'Checking current scene…',
    'vr.switch_tabletop': 'Switch to VR Tabletop Tasks',
    'vr.tracking_waiting': 'Headset: Waiting for connection',
    'vr.tracking_prefix': 'Headset: {status}',
    'vr.scene_fixed': 'Scene: Fixed-Wrist Grasp (VR requires "VR Tabletop Tasks")',
    'vr.scene_ready': 'Scene: VR Tabletop Tasks (Ready)',
    'vr.m1_title': 'Method 1: One-Click USB Connection',
    'vr.m1_badge': 'Recommended · Lowest Latency · No Cert Prompt',
    'vr.usb_checking': 'Detecting local ADB and Quest USB devices…',
    'vr.usb_connect': 'USB One-Click Connect & Launch',
    'vr.usb_refresh': 'Refresh',
    'vr.adb_install_label': 'Install ADB:',
    'vr.copy_cmd': 'Copy Command',
    'vr.copied': 'Copied ✓',
    'vr.copy_url': 'Copy URL',
    'vr.wifi_adb_enable': 'Enable Wireless ADB (5555)',
    'vr.wifi_adb_enable_title': 'Click once while USB is connected, then unplug for wireless ADB',
    'vr.wifi_adb_placeholder': 'Quest IP (e.g. 192.168.111.88)',
    'vr.wifi_adb_connect': 'Wireless ADB Connect',
    'vr.m2_title': 'Method 2: Wi-Fi Direct Connection',
    'vr.m2_badge': 'No Cable · No ADB Required',
    'vr.m2_desc_html': 'Ensure Quest and this PC are on the same Wi-Fi, open the HTTPS URL below in the Quest browser (on first certificate warning click <strong>Advanced → Proceed</strong>), then click <strong>Enter VR Scene</strong> in the top-right:',
    'vr.tips_html': '<strong>In-headset left controller:</strong> <strong>Left Trigger</strong> = Align horizontal table; <strong>Left Y</strong> = Toggle force feedback; <strong>AR Overlap Calibration</strong> = Start via web "Start AR Overlap Calibration" button (then <strong>Left Trigger / X</strong> to confirm &amp; save, <strong>Left Grip</strong> to reposition, <strong>Left Y</strong> to cancel).',
    'vr.usb_no_adb_with_dev': 'Detected {product} on USB, but adb is not installed on this PC (install below for one-click launch).',
    'vr.usb_no_adb': 'adb is not installed on this PC (install below for USB one-click connect, or use Method 2 Wi-Fi Direct).',
    'vr.usb_ready': 'Headset detected: {tag}{serial} ({transport} · Ready)',
    'vr.usb_unauth': 'Headset {serial} USB debugging unauthorized: put on the headset and click "Always allow from this computer".',
    'vr.usb_not_ready': 'Detected {product} on USB, but ADB is not ready: enable Developer Mode and USB Debugging on the headset.',
    'vr.usb_none': 'ADB ready, no Quest detected yet: plug in USB-C cable and allow "USB Debugging" in the headset.',
    'vr.lan_err': 'LAN HTTPS unavailable: {err}',
    'vr.lan_none': 'No usable LAN HTTPS addresses detected.',
    'vr.refreshing': 'Refreshing VR connection status…',
    'vr.connecting': 'Connecting to Quest headset…',
    'vr.req_failed': 'Request failed ({status})',
    'vr.connect_started': 'Connection initiated',
    'vr.connect_failed': 'Connection failed',
    'vr.req_timeout': 'Request timed out or disconnected — check if the server is online.',
    'vr.switching_to_tabletop': 'Switching to "VR Tabletop Tasks"…',
    'vr.switched_to_tabletop': 'Triggered switch to "VR Tabletop Tasks", reloading shortly…',
    'vr.switch_failed': 'Scene switch failed — click the "VR Tabletop Tasks" tab in the header.',
    'vr.rescanning': 'Rescanning USB / ADB devices…',
    'vr.rescanned': 'Detection refreshed.',

    // 3D Force Diagnostics HUD (diagnostics.js)
    'hud.mode_waiting': 'Waiting for feedback frame',
    'hud.mode_active': 'Hardware Torque Active',
    'hud.mode_requested': 'Requested · Waiting for frame',
    'hud.mode_preview': 'Sim Feedback Preview',
    'hud.right_wrist': 'Right Wrist',
    'hud.contact': 'Contact',
    'hud.contact_hit': 'Object Loaded',
    'hud.contact_free': 'Free Space',
    'hud.left_hand': 'Left Hand',
    'hud.left_optical': 'Optical Tracking',
    'hud.left_ctrl': 'Controller Support',
    'hud.left_waiting': 'Waiting',
    'hud.glove_input': 'Glove Input',
    'hud.loaded_axes': 'Loaded Axes',
    'hud.waiting_contact': 'Waiting for contact',
    'hud.none': 'None',
    'hud.light_touch': 'Light Touch',
    'hud.nominal_torque': 'Nominal Torque',
    'hud.axis_current': 'Axis Current',
    'hud.loads_title': 'Contact Loads',
    'hud.loads_sub_16': 'J1–J16 · Model Nominal Torque (mN·m)',
    'hud.loads_sub_12': 'J1–J12 · Model Nominal Torque (mN·m)',

    // 3D Calibration Guide HUD (calibration-guide.js)
    'calhud.fb_on': 'ON',
    'calhud.fb_standby': 'Standby',
    'calhud.fb_off': 'OFF',
    'calhud.banner_align': '[L Trigger] Align Table   |   [L Y] Force ({fb})   |   [L X] AR Calib',
    'calhud.banner_idle': 'Left Ctrl: Y = Force ({fb})   |   Trigger = Align Table   |   X / Grip = AR Calib',
    'calhud.title': 'AR Overlap Calibration (Left Controller)',
    'calhud.ctrl_tracked': '● Right Ctrl Tracked',
    'calhud.ctrl_waiting': '○ Waiting Right Ctrl',
    'calhud.step1': '1. Place your real right glove inside the static virtual hand until aligned',
    'calhud.step2': '2. Press [Left Grip] to reposition the virtual hand in front of you',
    'calhud.step3': '3. Hold steady and press [Left Trigger / X] to confirm & auto-save',
    'calhud.footer': '[L Trigger / X] Confirm & Save   |   [L Grip] Reposition   |   [L Y] Cancel',

    // Tab 3: Real-Hand Force Feedback (ve33_sharpa.html / ve33_sharpa.js / sharpa-viewer.js)
    'sharpa.page_title': 'SuperDex · Real-Hand Force Feedback',
    'sharpa.h1': 'Real-Hand Force Feedback',
    'sharpa.panel_aria': 'Real-hand force feedback console',
    'sharpa.preview_aria': 'Synced split-screen 3D visualization for MotorHand and dexterous hand',
    'sharpa.robot_tabs_aria': 'Dexterous hand selector',
    'sharpa.stop': 'Emergency Stop (Esc)',
    'sharpa.left_init': 'Left: MotorHand Exoskeleton',
    'sharpa.right_init': 'Right: Initializing 3D Hand View…',
    'sharpa.reset_cam': 'Reset Sync View',
    'sharpa.sync_tip': 'Synced Dual View · Drag Rotate · Scroll Zoom · Right-Drag Pan',
    'sharpa.pads_on': 'Soft Pads: ON',
    'sharpa.pads_off': 'Soft Pads: OFF',
    'sharpa.pads_title': 'Toggle WujiHand2 palm and fingertip soft pads visibility',
    'sharpa.discover': 'Auto Discover',
    'sharpa.not_scanned': 'Not Scanned',
    'sharpa.scanning_badge': 'Scanning…',
    'sharpa.no_device_badge': 'No Online Device',
    'sharpa.detected': 'Detected: {brief}',
    'sharpa.connected_badge': 'Connected: {brief}',
    'sharpa.device_picker_aria': 'Select discovered device',
    'sharpa.fb_mode_aria': 'Real-hand force feedback mode',
    'sharpa.fb_linear': 'Current Feedforward',
    'sharpa.fb_linear_title': 'Pure MIT torque/current feedforward (Kp=0, Kd=0, τ_ff) — transparent free motion & proportional load feedback',
    'sharpa.fb_impedance': 'Position Impedance',
    'sharpa.fb_impedance_title': 'Contact-gated driver position impedance (Pos + Kp + Kd)',
    'sharpa.start_sim': 'Start Sim',
    'sharpa.sim_demo': 'Sim Demo',
    'sharpa.wave_stop': 'Stop Demo',
    'sharpa.wave_stop_title': 'Stop without pausing. On hardware, disable the hand, then gently home the glove and release torque. Press Esc for an emergency stop.',
    'sharpa.wave_stopped': 'Demo stopped.',
    'sharpa.wave_old_service': 'This server does not support Sharpa demos. Update and restart the service before starting a demo.',
    'sharpa.wave_sim_title': 'The simulated Sharpa WaveSE right hand and virtual 16-axis glove move together in a 20-second loop. Pause to take over.',
    'sharpa.wave_real_title': 'Run a four-stage loop with the Sharpa WaveSE right hand and 16-axis glove. Keep the hand empty.',
    'sharpa.wave_verify': 'Stop the current session and verify the right hand and glove. The hand must be disabled before the hardware demo.',
    'sharpa.wave_confirm': 'Start the hardware demo on the Sharpa WaveSE right hand (SN {serial}) and 16-axis glove ({port})?\nKeep the hand empty. Do not hold any object. The hand and glove will repeatedly open, flex the fingers, close and reopen. Clear the workspace. Pause before taking over. Press Esc to stop.',
    'sharpa.wave_sim_started': 'Pause and press Space to take over. Press Space again to hand back control. Playback continues while all fingers smoothly catch up to the current trajectory. No manual alignment is needed.',
    'sharpa.wave_real_started': 'Sharpa hardware demo requested. Keep the hand empty. Pause before taking over. Press Esc to stop.',
    'sharpa.wave_demo_manual': 'Press Space to hand back control directly. Playback continues while all fingers smoothly catch up to the current trajectory. No manual alignment is needed.',
    'sharpa.wave_demo_blending': 'Playback continues while all fingers smoothly catch up to the current trajectory. Press Space to take over again.',
    'sharpa.wave_demo_blocked': 'The previous demo version blocked handover. You still have manual control. Stop this demo manually, then start the updated demo.',
    'sharpa.wave_demo_blocked_btn': 'Manual control retained',
    'sharpa.wave_paused': 'Holding the current pose. Press Space to take over or choose Resume Demo.',
    'sharpa.virtual_title': 'Virtual glove · Simulation only',
    'sharpa.virtual_tip': 'Adjust the fingers and press Space to hand back control. Playback continues as all fingers smoothly catch up to the current trajectory.',
    'sharpa.virtual_index': 'Flex Index Slightly',
    'sharpa.virtual_grip': 'Close Four Fingers',
    'sharpa.virtual_restore': 'Restore Takeover Pose (optional)',
    'sharpa.sim_demo_title': '4-action sim loop: 1. Full Open (w/ Splay) → 2. Sequential 4-Finger Pinch → 3. Full Open & Close → 4. Parallel Fist',
    'sharpa.start_real': 'Start Real',
    'sharpa.switch_real': 'Switch to Real',
    'sharpa.real_demo': 'Real Demo',
    'sharpa.switch_real_demo': 'Switch to Real Demo',
    'sharpa.real_demo_title': '4-action hardware demo loop (drives real WujiHand2 + physical MotorHand together; click Pause Demo first before takeover or sync home)',
    'sharpa.homing_short': 'Homing…',
    'sharpa.takeover_short': 'Takeover',
    'sharpa.resume_demo': 'Resume Demo',
    'sharpa.pause_demo': 'Pause Demo',
    'sharpa.home_takeover': 'Home & Hold',
    'sharpa.home_takeover_title': 'Smoothly sync-home both WujiHand2 and MotorHand to zero (~1.8s, avoids 120° wrap boundary), then click "Zero-Pose Takeover (Space)"',
    'sharpa.homing_dual': 'Dual Homing…',
    'sharpa.homed_hold_btn': 'At Zero (Ready)',
    'sharpa.home_stop': 'Sync Home & Stop',
    'sharpa.home_stop_title': 'Available while demo is paused: smoothly sync-home both WujiHand2 and MotorHand (~1.8s) and safely stop demo',
    'sharpa.homing_dual_sync': 'Sync Homing…',
    'sharpa.connecting': 'Connecting…',
    'sharpa.target_aria': 'Record and replay target',
    'sharpa.target_real': 'Real',
    'sharpa.target_sim': 'Sim',
    'sharpa.record': 'Record Data',
    'sharpa.record_sim_start': 'Start Sim Recording',
    'sharpa.record_stop': 'Stop & Save',
    'sharpa.traj_aria': 'Recorded trajectories',
    'sharpa.no_traj': '(No {robot} trajectories)',
    'sharpa.no_traj_generic': '(No recorded trajectories)',
    'sharpa.refresh': 'Refresh',
    'sharpa.replay': 'Replay Data',
    'sharpa.takeover': 'Human Takeover (Space)',
    'sharpa.handover': 'Hand Back Control (Space)',
    'sharpa.handover_retry': 'Retry Handover (Space)',
    'sharpa.wave_manual': 'Press Space to hand back control. Playback continues while the fingers smoothly catch up to the current trajectory. No manual alignment is needed.',
    'sharpa.wave_waiting': '{robot} · Waiting for a new observation · Manual control retained',
    'sharpa.wave_waiting_btn': 'Waiting for observation…',
    'sharpa.wave_waiting_tip': 'Reading the current pose. You still have manual control while waiting for a new observation.',
    'sharpa.wave_blending': 'Playback continues while the fingers smoothly catch up to the current trajectory. Press Space to take over again.',
    'sharpa.wave_returning': '{robot} · Playing while aligning',
    'sharpa.wave_returning_short': 'Aligning…',
    'sharpa.wave_held': 'Holding the grip targets for {fingers}. Take over again to adjust them.',
    'sharpa.wave_grasp_conflict': 'The grasp could become unstable. Secure the object and check contact before handing back control.',
    'sharpa.wave_pose_mismatch': 'The hand cannot safely follow the current trajectory yet. Check that the hand is stable before retrying.',
    'sharpa.handover_blocked': '{robot} · Handover blocked · Manual control retained',
    'sharpa.handover_blending': '{robot} · Handing back control',
    'sharpa.handover_blending_tip': 'Control is changing gradually. Press Space to take over again.',
    'sharpa.handover_grasp_conflict': 'The target could loosen your grasp. Keep the object secure and retry when the target matches your grasp.',
    'sharpa.handover_pose_mismatch': 'The hand pose is too far from the target. Keep the object stable and retry when the poses are closer.',
    'sharpa.handover_stale_action': 'The target has expired. Wait for a fresh target before trying again.',
    'sharpa.handover_contact_lost': 'Contact was lost. Secure the object and restore contact before trying again.',
    'sharpa.handover_unknown': 'Check the hand pose and grasp before trying again.',
    'sharpa.handover_fingers': 'Protected fingers include {fingers}.',
    'sharpa.takeover_zero': 'Zero-Pose Takeover (Space)',
    'sharpa.takeover_pause_first': 'Pause Demo Before Takeover',
    'sharpa.takeover_start': 'Start Takeover (Space)',
    'sharpa.drawer_title': 'Live Telemetry & Runtime Logs',
    'sharpa.drawer_hint': 'Joint Pose & Force · Glove Feedforward / Impedance · Native Logs',
    'sharpa.joints_heading': '{robot} {dof}-DOF Live Pose & Force Feedback',
    'sharpa.joints_col_name': '{robot} Joint',
    'sharpa.col_actual': 'Actual rad',
    'sharpa.col_target': 'Target rad',
    'sharpa.col_load_a': 'Load Current A',
    'sharpa.col_load_nm': 'Load Torque N·m',
    'sharpa.col_contact': 'Contact',
    'sharpa.hit': '● Hit',
    'sharpa.glove_heading': 'MotorHand {dof}-DOF Position Impedance Feedback',
    'sharpa.glove_heading_linear': 'MotorHand {dof}-DOF Current Feedforward Feedback',
    'sharpa.col_axis': 'Axis',
    'sharpa.col_est_nm': 'Est. Torque mN·m',
    'sharpa.logs_heading': 'Runtime Logs ({binary})',
    'sharpa.logs_empty': 'No active control session yet.',
    'sharpa.side_left': 'Left',
    'sharpa.side_right': 'Right',
    'sharpa.viewer_left': 'Left: MotorHand {glove}{contact}',
    'sharpa.viewer_left_loading': 'Left: Loading MotorHand {glove}…',
    'sharpa.viewer_right_loading': 'Right: Loading {robot}…',
    'sharpa.viewer_right_ready': 'Right: {robot} · Ready',
    'sharpa.viewer_force_tag': ' · Force: {fingers}',
    'sharpa.viewer_demo_homing_stop': 'Right: {robot} · {kind} Sync Homing & Stopping…',
    'sharpa.viewer_demo_homing_takeover': 'Right: {robot} · {kind} Sync Homing for Takeover…',
    'sharpa.viewer_demo_takeover': 'Right: {robot} · {kind} Takeover Active{contact}',
    'sharpa.viewer_homed_hold': 'Right: {robot} · Dual Homed Hold (Click Takeover / Space)',
    'sharpa.viewer_demo_paused': 'Right: {robot} · {kind} Paused · Space to take over{stage}',
    'sharpa.viewer_demo_running': 'Right: {robot} · {kind}{stage}',
    'sharpa.viewer_right_status': 'Right: {robot} · {mode}{contact}',
    'sharpa.viewer_mode_homing': 'Sync Homing for Takeover…',
    'sharpa.viewer_mode_homed_hold': 'Dual Homed Hold (Click Takeover / Space)',
    'sharpa.viewer_mode_sim_sync': 'Sim Teleop Sync',
    'sharpa.viewer_mode_real_sync': 'Real-Time Hardware Sync',
    'sharpa.viewer_mode_standby': 'Standby Preview',
    'sharpa.status_demo_homing_stop': '{robot} · {kind} Sync Homing & Stopping… ({pct}%)',
    'sharpa.status_demo_homing_takeover': '{robot} · {kind} Sync Homing for Takeover… ({pct}%)',
    'sharpa.status_demo_takeover': '{robot} · {kind} Takeover Active',
    'sharpa.status_homed_hold': '{robot} · Dual Homed Hold · Click "Zero-Pose Takeover"',
    'sharpa.status_demo_paused': '{robot} · {kind} Paused · Space to take over{stage}',
    'sharpa.status_demo_running': '{robot} · {kind}{stage}',
    'sharpa.status_homing_takeover': '{robot} · Sync Homing for Takeover… ({pct}%)',
    'sharpa.status_role_sim': 'Sim Teleop',
    'sharpa.status_role_real': 'Real-Hand Feedback',
    'sharpa.status_role_takeover': 'Human Takeover',
    'sharpa.status_role_replay': 'Replaying',
    'sharpa.status_rec_tag': ' · Recording',
    'sharpa.status_stopped': 'Stopped · {err}',
    'sharpa.status_standby': 'Standby · {robot}',
    'sharpa.status_connected': 'Connected · {robot}',
    'sharpa.status_missing_bin': 'Missing {binary}',
    'sharpa.msg_comm_failed': 'Control communication failed: {err}',
    'sharpa.msg_discovering': 'Scanning for {robot} devices…',
    'sharpa.msg_discovering_auto': 'Scanning & auto-connecting online hands…',
    'sharpa.msg_discovered_one': 'Auto-detected: {brief}',
    'sharpa.msg_auto_connected': 'Auto-connected: {brief} (MIT Current Feedforward ready)',
    'sharpa.msg_discovered_many': 'Detected {n} devices — select from the dropdown.',
    'sharpa.msg_discovered_none': 'No online {robot} found — check cable/power or click "Start Sim".',
    'sharpa.msg_demo_sim_resumed': 'Resumed 4-action simulation demo.',
    'sharpa.msg_demo_sim_paused': 'Sim demo paused in hold pose (torque maintained). Click "Start Takeover (Space)", "Resume Demo", or "Sync Home & Stop".',
    'sharpa.msg_demo_sim_started': 'Started 4-action sim demo via bidirectional solver; click "Pause Demo" first before takeover.',
    'sharpa.msg_demo_real_resumed': 'Resumed 4-action hardware demo.',
    'sharpa.msg_demo_real_paused': 'Real demo paused in hold pose (torque maintained). Click "Start Takeover (Space)", "Resume Demo", or "Sync Home & Stop".',
    'sharpa.msg_demo_real_started': 'Started WujiHand2 4-action hardware demo; click "Pause Demo" first before takeover or sync home.',
    'sharpa.msg_home_takeover_req': 'Running synchronized smooth homing to zero-hold for WujiHand2 & MotorHand…',
    'sharpa.msg_home_takeover_ok': 'Sync homing in progress (~1.8s). Both hands will hold at zero — click "Zero-Pose Takeover (Space)" when ready.',
    'sharpa.msg_home_stop_req': 'Running synchronized smooth homing and stopping demo…',
    'sharpa.msg_home_stop_ok': 'Sync homing in progress (~1.8s). Demo will safely stop upon reaching zero.',
    'sharpa.msg_servo_homing': 'Running 2s smooth servo homing on glove…',
    'sharpa.servo_blocked': 'Servo Home Unavailable',
    'sharpa.servo_blocked_title': 'Check the glove connection, device status and active session before homing.',
    'sharpa.servo_glove': 'Glove Servo Home (2s)',
    'sharpa.servo_dual': 'Dual Servo Home · {robot}',
    'sharpa.servo_dual_title': 'Home the real {robot} and MotorHand glove, then disable the hand and release torque on the glove.',
    'sharpa.servo_confirm_dual': 'Home the connected {robot} ({side}, SN {serial}) and MotorHand {glove} glove?\nThis stops the current session and moves both devices to zero. After homing, the system will disable the hand and release torque on the glove.\nClear the workspace before continuing. Press Esc to stop.',
    'sharpa.servo_busy': 'Servo Homing…',
    'sharpa.servo_busy_title': 'Homing in progress. Press Esc to stop.',
    'sharpa.servo_unconfirmed': 'Hand disablement and glove torque release are unconfirmed. Check both devices immediately.',
    'sharpa.servo_unknown': 'Checking Home Status…',
    'sharpa.servo_unknown_title': 'Waiting for a device update. Press Esc to stop.',
    'sharpa.msg_rec_saved': 'Recording stopped and saved.',
    'sharpa.msg_select_traj': 'Please record and select a trajectory first.',
    'sharpa.msg_pause_before_space': 'Click "Pause Demo" first to hold pose with torque before pressing Space to take over.',
    'sharpa.msg_switching_task': 'Switching to "{label}"…',
    'sharpa.msg_switch_failed': 'Switch failed, please retry.',
    'sharpa.msg_switching_model': 'Switching hand model…',
    'sharpa.msg_switching_task_generic': 'Switching task…',
    'sharpa.confirm_start_real': 'About to {action} and enable real-hand position-impedance force feedback{rec}.\nEnsure the area around the robot hand and glove is clear; press Esc anytime for emergency stop.',
    'sharpa.confirm_start_real_linear': 'About to {action} and enable real-hand MIT current-feedforward force feedback{rec}.\nEnsure the area around the robot hand and glove is clear; press Esc anytime for emergency stop.',
    'sharpa.confirm_action_switch': 'stop current simulation and start {robot} hardware',
    'sharpa.confirm_action_start': 'start {robot} hardware',
    'sharpa.confirm_rec_suffix': ' (with trajectory recording)',
    'sharpa.confirm_real_demo': 'About to {heading} (bidirectional synced motion: real WujiHand2 + physical MotorHand 16-DOF exoskeleton).\n• Sequence: Full Open (w/ Splay) → Sequential 4-Finger Pinch → Full Open & Close → Parallel Fist\n• Click "Pause Demo" first to hold pose before takeover or sync home\n• Ensure the workspace is clear; press Esc anytime for emergency stop.',
    'sharpa.confirm_real_demo_switch': 'stop current simulation and start WujiHand2 4-action hardware demo',
    'sharpa.confirm_real_demo_start': 'start WujiHand2 4-action hardware demo',
    'sharpa.confirm_replay_sim': 'About to start {robot} simulation replay (drives physical MotorHand glove along trajectory without real dexterous hand; Space = takeover, Esc = emergency stop):\nTrajectory: {name}',
    'sharpa.confirm_replay_real': 'About to start {robot} hardware replay (real dexterous hand + physical MotorHand synced motion; Space = takeover, Esc = emergency stop):\nTrajectory: {name}',

    // Unified Telemetry View Switcher & Real-Time Charts (all 3 demos)
    'telemetry.view_label': 'Display Mode',
    'telemetry.view_aria': 'Select telemetry display mode',
    'telemetry.mode_table': 'Table View',
    'telemetry.mode_angles': 'Angle Curves',
    'telemetry.mode_force': 'Force Feedback Curves',
    'finger.thumb': 'Thumb',
    'finger.index': 'Index',
    'finger.middle': 'Middle',
    'finger.ring': 'Ring',
    'finger.pinky': 'Pinky',
    'chart.joint_scope': 'Analyze',
    'chart.scope_all': 'All Fingers',
    'chart.group_fingers': 'By Finger',
    'chart.group_joints': 'Single Joint Comparison',
    'chart.window': 'Window',
    'chart.pause': 'Pause',
    'chart.resume': 'Resume',
    'chart.clear': 'Clear',
    'chart.prev_joint': 'Previous joint',
    'chart.next_joint': 'Next joint',
    'chart.dev_glove': 'MotorHand (16-DOF)',
    'chart.dev_wuji': 'WujiHand2 (20-DOF)',
    'chart.dev_sharpa': 'Sharpa WaveSE (22-DOF)',
    'chart.curve_input_deg': 'Input Angle (°)',
    'chart.curve_sim_deg': 'Sim Angle (°)',
    'chart.curve_actual_deg': 'Actual Angle (°)',
    'chart.curve_target_deg': 'Target Angle (°)',
    'chart.curve_sim_force': 'Simulation Force (Feedback Scale)',
    'chart.curve_hw_resp': 'Real Hardware Response',
    'chart.curve_nominal_plan': 'Planned Nominal Target',
    'chart.curve_wuji_load': 'WujiHand2 / Sim Load',
    'chart.curve_sharpa_load': 'Sharpa WaveSE / Sim Load',
    'chart.curve_glove_resp': 'Glove Hardware Response',
    'chart.raw_proj': 'raw',
    'chart.short_sim': 'Sim',
    'chart.short_real': 'Real',
    'chart.delta': 'Δ (Real − Sim)',
    'chart.hw_off': 'HW Off',
    'chart.legend_fingers_note': 'Finger Color Key (click to isolate):',
    'chart.style_flex': 'Solid: MCP / CMC Flex',
    'chart.style_pip': 'Dashed: PIP / DIP / IP',
    'chart.style_abd': 'Dotted: Abduction / Splay',
    'chart.tip_select_joint': 'Tip: pick a single joint above (or ◀ / ▶) for direct Simulation vs. Hardware curve comparison.',
    'chart.compare_hint_force': 'Comparing Simulation curve vs. Real Hardware response on this joint (use ◀ / ▶ to cycle joints).',
    'chart.compare_hint_angle': 'Comparing Real/Input angle vs. Sim/Target angle on this joint (use ◀ / ▶ to cycle joints).',
    'chart.waiting_data': 'Waiting for live telemetry frames…',
    'chart.waiting_current': 'Waiting for real hardware current (enable force feedback)…',
    'chart.waiting_pad_force': 'Waiting for real hardware current to compute fingerpad force…',
    'chart.pane_angles': 'Joint Angle Curves (°)',
    'chart.pane_force': 'Force Feedback Curves (mN·m)',
    'chart.current_title_motor': 'Real Motor Current Curves (A)',
    'chart.current_title_hand_a': '{robot} Real Joint Current (A)',
    'chart.right_tab_current': 'Motor Current (A)',
    'chart.right_tab_pad_force': 'Pad Theory Force (N)',
    'chart.current_actual': 'Measured Current',
    'chart.current_win_peak': 'Window Peak |I|',
    'chart.current_summary': 'Σ|I| {sum} A · Peak {peak} A',
    'chart.current_hw_off': 'MIT Off',
    'chart.pad_label': 'Pad Theory (N)',
    'chart.pad_proximal': 'Prox',
    'chart.pad_middle': 'Mid',
    'chart.pad_distal': 'Distal',
    'chart.pad_formula_tip': 'Pure electromechanical theory: F = |I| · Kt / r_eff (Kt = 0.2971 N·m/A, zero-pose closed-chain r_eff, no friction loss)',
    'chart.pad_summary': 'Avg {avg} N · Peak {peak} N',
    'chart.pad_force_val': 'Theory Pad Force',
    'chart.pad_lever_arm': 'Lever r_eff',
    'chart.pad_win_peak': 'Window Peak',
    'chart.pad_not_acting': 'No torque on this pad',
  },
  zh: {
    'lang.toggle_title': '切换中英文 / Switch language',
    'lang.toggle_aria': '切换中英文界面',
    'nav.task_aria': '仿真任务切换',
    'tab.local_grasp': '固定腕部抓握',
    'tab.tabletop': 'VR 桌面多物体',
    'tab.sharpa_real': '真机力反馈',
    'btn.servo_home': '手动伺服回零 (2s)',
    'btn.servo_home_stop': '急停回零',
    'btn.servo_home_running': '伺服回零中 (2s)…',
    'btn.servo_home_title': '在 2 秒内以柔顺限流模式将真机手套平滑伺服回到标定零位并自动卸力',

    'wrist.page_title': 'SuperDex · MotorHand 接触诊断',
    'wrist.h1_default': '右手与二阶魔方',
    'wrist.h1_local_grasp': 'MotorHand {model} 本地抓握',
    'wrist.h1_tabletop': 'MotorHand {model} VR 桌面任务',
    'wrist.h1_palm_test': 'MotorHand {model} 掌心测试',
    'wrist.h1_cube': '右手与二阶魔方 ({model})',
    'wrist.preview_aria': '实时仿真与受力诊断视窗',
    'wrist.connect_vr': '连接 VR',
    'mh.connect_btn': '连接 MotorHand',
    'mh.reconnect_btn': '重连 MotorHand',
    'mh.connected_btn': 'MotorHand 已连接 ({online}/{dof})',
    'mh.connected_port_btn': 'MotorHand · {port}',
    'mh.waiting_btn': 'MotorHand 等待回包 ({online}/{dof})',
    'mh.disconnected_btn': 'MotorHand 未连接',
    'mh.modal_aria': '连接 MotorHand 外骨骼手套',
    'mh.modal_title': '连接 MotorHand（USB 串口）',
    'mh.badge_connected': 'MotorHand：已连接（{online}/{dof} 轴在线）',
    'mh.badge_waiting': 'MotorHand：串口已打开（{online}/{dof} 轴在线）',
    'mh.badge_demo': 'MotorHand：离线演示模式（未连真机）',
    'mh.badge_disconnected': 'MotorHand：未连接',
    'mh.port_current': '当前串口：{port}',
    'mh.port_none': '当前串口：未连接',
    'mh.select_port_title': 'USB 串口设备',
    'mh.select_port_desc': '请确认 MotorHand G4 网关 USB 已插好且 24V 供电开启，选择串口后点击连接。',
    'mh.no_ports': '（未检测到 USB 串口设备）',
    'mh.no_perm': '无读写权限',
    'mh.refresh': '刷新串口',
    'mh.connect_action': '连接 / 重连 MotorHand',
    'mh.disconnect_action': '断开（切回离线预览）',
    'mh.connecting': '正在连接 MotorHand（{port}）…',
    'mh.connected_msg': '已连接 MotorHand：{port}',
    'mh.disconnecting': '正在断开 MotorHand 串口…',
    'mh.disconnected_msg': '已断开 MotorHand 串口（切回离线预览）。',
    'mh.disconnect_failed': '断开串口失败。',
    'mh.scan_failed': '扫描串口失败：{err}',
    'mh.connect_failed': '连接 MotorHand 失败：{err}',
    'wrist.vr_tracking': 'VR 已连接 · 跟踪中',
    'wrist.vr_connected': 'VR 已连接 · 待对齐',
    'wrist.enter_xr': '进入头显场景',
    'wrist.scene_task': '场景任务',
    'wrist.tabletop_aria': '桌面任务切换',
    'wrist.midi_on': '琴声：开',
    'wrist.midi_off': '琴声：关',
    'wrist.midi_idle': '♪ 按下琴键即可发声',
    'wrist.midi_playing': '♪ 弹奏中: {notes}',
    'wrist.cube_mode': '魔方模式',
    'wrist.cube_fixed': '固定中心',
    'wrist.cube_free': '自由抓取',
    'wrist.reset_scene': '初始化场景',
    'wrist.right_wrist': '右腕定位',
    'wrist.source_controller': '右手柄',
    'wrist.source_hand': '光学手部追踪',
    'wrist.show_diagnostics': '显示半透明受力手',
    'wrist.force_scale': '颜色满量程',
    'wrist.loading_model': '正在加载模型…',
    'wrist.status_local_ready': '固定腕部已就绪。',
    'wrist.status_desktop_preview': '桌面预览已连接。请点击右上角「连接 VR」接入 Meta Quest 头显。',
    'wrist.status_palm_ready': '固定腕部与掌心球已就绪。',
    'wrist.status_tabletop_ready': '桌面与测试方块已就绪。',
    'wrist.status_cube_ready': '手部与魔方已就绪。',
    'wrist.status_entering_xr': '正在进入 Quest 沉浸场景',
    'wrist.status_xr_running': '沉浸场景运行中',
    'wrist.status_xr_exited': '已退出沉浸场景。',
    'wrist.status_load_failed': '加载失败：{err}',
    'wrist.err_incomplete_links': '模型链接不完整',
    'wrist.xr_hint_html': '头显内左手柄操作：<strong>左手 Y 键</strong> = 开启 / 关闭力反馈；<strong>左手扳机</strong> = 对齐水平桌面；虚实重合标定仅通过网页「进入虚实重合标定」按钮进入（标定中按左手扳机 / X 确认保存、侧握重摆位置、Y 取消）。',

    'cal.section_aria': '手柄 6DoF 虚实重合标定',
    'cal.title': '虚实重合标定（网页按钮进入 · 头显内确认）',
    'cal.current_uncal': '当前: 未标定',
    'cal.current_prefix': '当前：{badge}',
    'cal.badge_6dof': '6DoF 已标定 · 杆臂 {offset}',
    'cal.badge_uncal': '未标定 · 偏移 {offset}',
    'cal.start': '进入虚实重合标定',
    'cal.cancel': '取消标定',
    'cal.reset': '清除标定',
    'cal.status_idle': '仅通过上方「进入虚实重合标定」按钮进入（不绑定手柄入口，避免误触）；进入后在头显内按【左手扳机 / X】确认保存、【左手侧握】重摆位置、【左手 Y】取消。',
    'cal.status_active': '虚实重合标定中：在头显里把真实右手手套伸进眼前虚拟手重合，按【左手扳机 / X 键】确认并自动保存（【左手侧握】重摆位置，【左手 Y】取消）。',
    'cal.warn_confirm_failed': '确认失败：请确保真实手套与虚拟手重合且右手柄在视野内',
    'cal.warn_no_right_ctrl': '未检测到右手柄 6DoF 位姿，请确保右手柄亮灯并在头显视野内',

    'grasp.section_aria': '本地抓握设置',
    'grasp.object': '物体',
    'grasp.none': '无物体',
    'grasp.size': '尺寸',
    'grasp.size_hint': '拖动时线框表示目标尺寸，实体显示当前碰撞尺寸；松手应用。',
    'grasp.hardness': '硬度（1 为刚体）',
    'grasp.rotation': '旋转',
    'grasp.clearance': '掌心空间不足，张手后物体将归位。',

    'demo.section_aria': '全轴交互式仿真控制',
    'demo.title_default': '全轴交互仿真控制（无硬件测试）',
    'demo.title_16': '全 16 轴交互仿真控制（含 J13–J16 四指侧摆 · 无硬件测试）',
    'demo.title_12': '全 12 轴交互仿真控制（无硬件测试）',
    'demo.mode_manual': '手动全轴控制中',
    'demo.mode_auto': '自动演示波形中',
    'demo.preset_auto': '自动演示',
    'demo.preset_open': '摊平零位',
    'demo.preset_fist': '握拳',
    'demo.preset_spread_out': '四指扇形张开',
    'demo.preset_spread_in': '四指并拢',
    'demo.preset_pinch_index': '食指对指',
    'demo.preset_pinch_middle': '中指对指',

    'g4.section_aria': 'MotorHand 网页控制台',
    'g4.heading': 'MotorHand 控制台',
    'g4.waiting_proc': '等待控制进程',
    'g4.enable': '启用力反馈',
    'g4.disable': '停止力反馈',
    'g4.align': '对齐右腕',
    'g4.home': '自动顶限位回零',
    'g4.home_title': '手套放支架上时，小电流自动轻靠伸直机械限位定零',
    'g4.zero': '标零并卸力',
    'g4.th_axis': '轴',
    'g4.th_motor': '模型电机',
    'g4.th_encoder': '编码器 °',
    'g4.th_input': '当前输入 rad',
    'g4.th_input_title': '最新编码器换算并按行程限位',
    'g4.th_frame_input': '同帧输入 rad',
    'g4.th_frame_input_title': '实际驱动这次物理求解的输入',
    'g4.th_sim': '仿真 rad',
    'g4.th_err': '同帧角差 rad',
    'g4.th_err_title': '同一物理帧内的仿真角减输入角',
    'g4.th_contact': '接触投影 N·m',
    'g4.th_contact_title': '仿真物理接触力投影至电机轴',
    'g4.th_pos': '位置补偿 mN·m',
    'g4.th_pos_title': '真实接触且方向相符时的角差补偿（按 10 mN·m / MIT 单位显示）',
    'g4.th_nominal': '名义 mN·m',
    'g4.th_nominal_title': '接触与位置力矩经滤波限幅后的模型名义值（按 10 mN·m / MIT 单位显示）',
    'g4.th_sent': '下发 mN·m',
    'g4.th_sent_title': '已提交 MIT 的前馈电机轴力矩（按 10 mN·m / MIT 单位显示）',
    'g4.th_current': '电机 A',
    'g4.th_age': '年龄 ms',
    'g4.th_state': '状态',
    'g4.mode_stale': '状态待更新',
    'g4.mode_rearm': '保护停止',
    'g4.mode_homing': '伺服回零中',
    'g4.mode_active': '输出中',
    'g4.mode_standby': '待命',
    'g4.mode_off': '关闭',
    'g4.interruption_tag': ' · 中断 {n} 次 · 上次 {reason}',
    'g4.handoff_tag': ' · 新帧接续 {n} 次 · 最近超期 {ms} ms',
    'g4.cal_demo': '演示模式 · 无真机输出',
    'g4.cal_homing': '自动顶限位回零中',
    'g4.cal_zeroing': '正在标零',
    'g4.cal_error': '标零/回零失败 · {err}',
    'g4.cal_done': '已标零',
    'g4.cal_pending': '待标零',
    'g4.tracks_stale': '等待新控制快照 · 上次采样 {ms} ms 前',
    'g4.tracks_axes_demo': '{online}/{dof} 轴演示',
    'g4.tracks_axes_online': '{online}/{dof} 轴在线',
    'g4.tracks_sample': '采集 {ms} ms',
    'g4.tracks_sim_use': '仿真使用 {ms} ms',
    'g4.tracks_contact': '接触帧 {ms} ms',
    'g4.tracks_pose': '定位 {ms} ms',
    'g4.tracks_max_err': '同帧最大角差 {err} rad',
    'g4.conn_lost': '网页控制连接中断',
    'g4.cmd_failed': '操作未提交，请检查连接后重试。',
    'g4.scene_reset_done': '场景已初始化',
    'g4.switching_tabletop': '正在切换至「{label}」…',
    'g4.switched_tabletop': '已切换至「{label}」',
    'g4.switching_task': '正在切换到「{label}」（手套保持在线与标零）…',
    'g4.loading_scene': '正在加载新场景，请稍候…',
    'g4.switching_model_rebuild': '正在切换手部自由度模型并重建场景，请稍候…',
    'g4.switching_model': '正在切换手部型号至 {label}（自动卸载旧闭链并加载新模型）…',
    'g4.model_switch_failed': '手部型号切换失败，请重试。',
    'g4.confirm_zero': '将关闭真机出力并重录零位。请保持手套在参考姿态。',
    'g4.confirm_home': '将用极小力矩轻推手指至伸直机械硬限位并自动保存零位。\n\n请确认手套已取下并放在支架上（切勿佩戴在人手上）！',

    'vr.modal_aria': '连接 Meta Quest VR 头显',
    'vr.modal_title': '连接 VR 头显（Meta Quest 3 / 3S）',
    'vr.close_aria': '关闭',
    'vr.checking_scene': '正在检查当前场景…',
    'vr.switch_tabletop': '切换到 VR 桌面多物体',
    'vr.tracking_waiting': '头显状态：等待接入',
    'vr.tracking_prefix': '头显状态：{status}',
    'vr.scene_fixed': '当前场景：固定腕部抓握（VR 需切至「VR 桌面多物体」）',
    'vr.scene_ready': '当前场景：VR 桌面多物体（已就绪）',
    'vr.m1_title': '方式一：USB 数据线一键连接',
    'vr.m1_badge': '推荐 · 最低延迟 · 免证书提示',
    'vr.usb_checking': '正在检测本机 ADB 与 Quest USB 设备…',
    'vr.usb_connect': 'USB 一键连接并打开头显',
    'vr.usb_refresh': '刷新检测',
    'vr.adb_install_label': '安装 ADB 命令：',
    'vr.copy_cmd': '复制命令',
    'vr.copied': '已复制 ✓',
    'vr.copy_url': '复制地址',
    'vr.wifi_adb_enable': '开启无线 ADB (5555)',
    'vr.wifi_adb_enable_title': '插 USB 时点击一次后即可拔线无线连接',
    'vr.wifi_adb_placeholder': 'Quest IP（如 192.168.111.88）',
    'vr.wifi_adb_connect': '无线 ADB 连接',
    'vr.m2_title': '方式二：Wi-Fi 无线直连',
    'vr.m2_badge': '免数据线 · 免安装 ADB',
    'vr.m2_desc_html': '确保 Quest 与本机在同一 Wi-Fi，在头显自带浏览器打开以下 HTTPS 地址（首次提示证书风险时点 <strong>高级 → 继续前往</strong>），再点右上角 <strong>进入头显场景</strong>：',
    'vr.tips_html': '<strong>头显内左手柄操作：</strong><strong>左手扳机</strong> = 对齐水平桌面；<strong>左手 Y</strong> = 开启 / 关闭力反馈；<strong>虚实重合标定</strong> = 通过网页「进入虚实重合标定」按钮进入（进入后按 <strong>左手扳机 / X</strong> 确认保存、<strong>左手侧握</strong> 重摆位置、<strong>左手 Y</strong> 取消）。',
    'vr.usb_no_adb_with_dev': '检测到 {product} 已接入 USB，但本机尚未安装 adb（安装后即可一键拉起头显页面）。',
    'vr.usb_no_adb': '本机尚未安装 adb（可按下方命令安装以启用 USB 一键直连，或直接使用方式二 Wi-Fi 无线直连）。',
    'vr.usb_ready': '已识别头显：{tag}{serial}（{transport} · 就绪）',
    'vr.usb_unauth': '头显 {serial} 未授权 USB 调试：请戴上头显点击「始终允许来自这台计算机」。',
    'vr.usb_not_ready': '检测到 {product} USB 连接，但 ADB 未就绪：请确认头显已开启开发者模式与 USB 调试。',
    'vr.usb_none': 'ADB 已就绪，尚未检测到 Quest 设备：请插入 USB-C 数据线并在头显内允许「USB 调试」。',
    'vr.lan_err': '局域网 HTTPS 未启用：{err}',
    'vr.lan_none': '未检测到可用的局域网 HTTPS 地址。',
    'vr.refreshing': '正在刷新 VR 连接状态…',
    'vr.connecting': '正在连接 Quest 头显…',
    'vr.req_failed': '请求失败 ({status})',
    'vr.connect_started': '已发起连接',
    'vr.connect_failed': '连接失败',
    'vr.req_timeout': '请求超时或连接中断，请检查服务是否在线。',
    'vr.switching_to_tabletop': '正在切换到「VR 桌面多物体」场景…',
    'vr.switched_to_tabletop': '已触发切换至「VR 桌面多物体」，页面即将自动刷新…',
    'vr.switch_failed': '切换场景失败，请直接点击顶部「VR 桌面多物体」标签。',
    'vr.rescanning': '正在重新检测 USB / ADB 设备…',
    'vr.rescanned': '检测已刷新。',

    'hud.mode_waiting': '等待有效反馈帧',
    'hud.mode_active': '真机出力已启用',
    'hud.mode_requested': '已请求启用 · 等待有效帧',
    'hud.mode_preview': '仿真反馈预览',
    'hud.right_wrist': '右腕',
    'hud.contact': '接触',
    'hud.contact_hit': '物体受力',
    'hud.contact_free': '自由空间',
    'hud.left_hand': '左手',
    'hud.left_optical': '光学追踪',
    'hud.left_ctrl': '手柄支撑',
    'hud.left_waiting': '等待追踪',
    'hud.glove_input': '手套输入',
    'hud.loaded_axes': '受力轴',
    'hud.waiting_contact': '等待有效接触帧',
    'hud.none': '无',
    'hud.light_touch': '轻触',
    'hud.nominal_torque': '名义力矩',
    'hud.axis_current': '同轴回报',
    'hud.loads_title': '接触载荷',
    'hud.loads_sub_16': 'J1–J16 · 模型名义力矩（mN·m）',
    'hud.loads_sub_12': 'J1–J12 · 模型名义力矩（mN·m）',

    'calhud.fb_on': '已开启',
    'calhud.fb_standby': '待命',
    'calhud.fb_off': '已关闭',
    'calhud.banner_align': '【左手扳机】对齐桌面   |   【左手 Y】力反馈({fb})   |   【左手 X】虚实标定',
    'calhud.banner_idle': '左手柄：Y = 开关力反馈（{fb}）   |   扳机 = 对齐桌面   |   X/侧握 = 虚实标定',
    'calhud.title': '虚实重合标定（全程左手柄操作）',
    'calhud.ctrl_tracked': '● 右手柄已追踪',
    'calhud.ctrl_waiting': '○ 等待右手柄追踪',
    'calhud.step1': '1. 把真实右手手套伸进眼前静止的虚拟手里，手背与五指完全重合',
    'calhud.step2': '2. 如果虚拟手位置不顺手，按【左手侧握键】把它重新摆到眼前',
    'calhud.step3': '3. 虚实重合后稳住右手，按【左手扳机 / X 键】确认并自动保存',
    'calhud.footer': '【左手扳机 / X】确认重合保存   |   【左手侧握】重摆位置   |   【左手 Y】取消',

    'sharpa.page_title': 'SuperDex · 真机力反馈',
    'sharpa.h1': '真机力反馈',
    'sharpa.panel_aria': '真机力反馈控制台',
    'sharpa.preview_aria': 'MotorHand 与灵巧手左右分屏同步 3D 实时可视化',
    'sharpa.robot_tabs_aria': '灵巧手切换',
    'sharpa.stop': '安全停止 (Esc)',
    'sharpa.left_init': '左：MotorHand 外骨骼手套',
    'sharpa.right_init': '右：正在初始化灵巧手 3D 视图…',
    'sharpa.reset_cam': '重置同步视角',
    'sharpa.sync_tip': '左右双窗同步视角 · 拖拽旋转 · 滚轮缩放 · 右键平移',
    'sharpa.pads_on': '软垫：开',
    'sharpa.pads_off': '软垫：关',
    'sharpa.pads_title': '切换是否显示 WujiHand2 掌心与指腹软垫',
    'sharpa.discover': '自动识别',
    'sharpa.not_scanned': '未扫描',
    'sharpa.scanning_badge': '正在扫描…',
    'sharpa.no_device_badge': '未检测到设备',
    'sharpa.detected': '已识别：{brief}',
    'sharpa.connected_badge': '已自动连接：{brief}',
    'sharpa.device_picker_aria': '选择已发现设备',
    'sharpa.fb_mode_aria': '真机力反馈模式切换',
    'sharpa.fb_linear': '电流前馈',
    'sharpa.fb_linear_title': '纯 MIT 力矩/电流前馈模式 (Kp=0, Kd=0, τ_ff) — 自由空间零阻尼透明跟随，受力按比例前馈回传',
    'sharpa.fb_impedance': '位置阻抗',
    'sharpa.fb_impedance_title': '接触门控驱动器位置阻抗模式 (Pos + Kp + Kd)',
    'sharpa.start_sim': '启动仿真',
    'sharpa.sim_demo': '仿真演示',
    'sharpa.wave_stop': '停止演示',
    'sharpa.wave_stop_title': '无需先暂停。真机模式下先让灵巧手失能，再让手套柔顺回零并卸力。紧急情况按 Esc。',
    'sharpa.wave_stopped': '演示已停止。',
    'sharpa.wave_old_service': '旧版服务不支持 Sharpa 演示。请更新并重启服务后再使用。',
    'sharpa.wave_sim_title': 'Sharpa WaveSE 仿真右手与 16 轴虚拟手套同步运动，每轮 20 秒。暂停后可接管。',
    'sharpa.wave_real_title': '使用已连接的 Sharpa WaveSE 右手和 16 轴手套，循环演示四组动作。空手演示，请勿持物。',
    'sharpa.wave_verify': '请先停止当前会话，确认右手已失能，再重新识别真机与手套。',
    'sharpa.wave_confirm': '确认启动 Sharpa WaveSE 右手（序列号 {serial}）与 16 轴手套（{port}）的真机演示？\n空手演示，请勿持物。灵巧手和手套会同步循环运动，依次张开、屈伸四指、合拢和松开。请确保周围安全。接管前先暂停，按 Esc 可急停。',
    'sharpa.wave_sim_started': '暂停后按空格接管，再按空格直接交还。无需手动对齐，演示继续播放，所有手指平滑回正。',
    'sharpa.wave_real_started': '已请求启动 Sharpa 真机演示。空手演示，请勿持物。接管前请先暂停，按 Esc 可急停。',
    'sharpa.wave_demo_manual': '按空格直接交还，无需手动对齐。演示继续播放，所有手指平滑跟上当前轨迹。',
    'sharpa.wave_demo_blending': '演示继续播放，所有手指正平滑跟上当前轨迹。按空格可重新接管。',
    'sharpa.wave_demo_blocked': '旧版演示交还受阻，仍由人手控制。请手动停止当前演示，再启动新版演示。',
    'sharpa.wave_demo_blocked_btn': '仍由人手控制',
    'sharpa.wave_paused': '当前姿态已保持。按空格键接管，或点击「继续演示」。',
    'sharpa.virtual_title': '虚拟手套 · 仅限仿真',
    'sharpa.virtual_tip': '微调食指或合拢四指后按空格直接交还。演示继续播放，所有手指平滑跟上当前轨迹。',
    'sharpa.virtual_index': '食指微调',
    'sharpa.virtual_grip': '四指合拢',
    'sharpa.virtual_restore': '回到接管姿态（可选）',
    'sharpa.sim_demo_title': '仿真演示四动作轮循：1.手掌完全张开(含侧摆) → 2.四指依次对指 → 3.完全张开(含侧摆)再并拢(无侧摆) → 4.平行握拳',
    'sharpa.start_real': '启动真机',
    'sharpa.switch_real': '切真机',
    'sharpa.real_demo': '真机演示',
    'sharpa.switch_real_demo': '切真机演示',
    'sharpa.real_demo_title': '真机四动作循环演示（同时驱动真机 WujiHand2 与实物 MotorHand 手套；中途需先点暂停演示保位再接管或同步回零）',
    'sharpa.homing_short': '回零中…',
    'sharpa.takeover_short': '接管中',
    'sharpa.resume_demo': '继续演示',
    'sharpa.pause_demo': '暂停演示',
    'sharpa.home_takeover': '回零待接管',
    'sharpa.home_takeover_title': '平滑同步将 WujiHand2 与 MotorHand 双端回零并保持零位（约 1.8s，避免 120° 边界问题），到位后再手动点击「人手接管 (Space)」',
    'sharpa.homing_dual': '双端回零中…',
    'sharpa.homed_hold_btn': '已在零位待接管',
    'sharpa.home_stop': '同步回零并关闭',
    'sharpa.home_stop_title': '仅在演示暂停保位时可用：平滑同步将 WujiHand2 与 MotorHand 双端回零（约 1.8s）后安全关闭演示',
    'sharpa.homing_dual_sync': '双端同步回零中…',
    'sharpa.connecting': '正在连接…',
    'sharpa.target_aria': '录制与回放目标',
    'sharpa.target_real': '真机',
    'sharpa.target_sim': '仿真',
    'sharpa.record': '数据录制',
    'sharpa.record_sim_start': '开始仿真录制',
    'sharpa.record_stop': '停止录制并保存',
    'sharpa.traj_aria': '已录轨迹',
    'sharpa.no_traj': '（暂无 {robot} 轨迹）',
    'sharpa.no_traj_generic': '（暂无已录制轨迹）',
    'sharpa.refresh': '刷新',
    'sharpa.replay': '数据回放',
    'sharpa.takeover': '人手接管 (Space)',
    'sharpa.handover': '交还控制 (Space)',
    'sharpa.handover_retry': '重新交还 (Space)',
    'sharpa.wave_manual': '按空格交还，无需手动对齐。系统会继续播放，手指平滑跟上当前轨迹。',
    'sharpa.wave_waiting': '{robot} · 等待新观测，仍由人手控制',
    'sharpa.wave_waiting_btn': '等待新观测…',
    'sharpa.wave_waiting_tip': '正在读取当前姿态，等待新观测期间仍由人手控制。',
    'sharpa.wave_blending': '系统继续播放，手指正平滑跟上当前轨迹。按空格可重新接管。',
    'sharpa.wave_returning': '{robot} · 播放中，手指正在回正',
    'sharpa.wave_returning_short': '回正中…',
    'sharpa.wave_held': '{fingers}保持交还时的握持目标，重新接管后可调整。',
    'sharpa.wave_grasp_conflict': '当前抓握可能不稳。请先稳住物体，确认接触可靠后再交还。',
    'sharpa.wave_pose_mismatch': '当前姿态暂时无法安全跟上演示轨迹。请确认手势稳定后再交还。',
    'sharpa.handover_blocked': '{robot} · 交还受阻，仍由人手控制',
    'sharpa.handover_blending': '{robot} · 交还过渡中',
    'sharpa.handover_blending_tip': '控制权正在平滑交还，需要时可按空格键重新接管。',
    'sharpa.handover_grasp_conflict': '目标动作可能松开当前抓握。请保持物体稳定，确认目标与当前抓握一致后再交还。',
    'sharpa.handover_pose_mismatch': '当前姿态与目标相差过大。请保持物体稳定，待姿态接近后再交还。',
    'sharpa.handover_stale_action': '目标动作已过期。请等目标更新后再交还。',
    'sharpa.handover_contact_lost': '抓握接触已丢失。请先稳住物体，确认接触恢复后再交还。',
    'sharpa.handover_unknown': '请确认当前姿态和抓握状态安全后再交还。',
    'sharpa.handover_fingers': '正在保护{fingers}。',
    'sharpa.takeover_zero': '零位人手接管 (Space)',
    'sharpa.takeover_pause_first': '先暂停演示再接管',
    'sharpa.takeover_start': '开始人手接管 (Space)',
    'sharpa.drawer_title': '实时遥测与运行日志',
    'sharpa.drawer_hint': '关节姿态与受力 · 手套电流前馈/阻抗 · 底层日志',
    'sharpa.joints_heading': '{robot} {dof} 轴实时姿态与受力反馈',
    'sharpa.joints_col_name': '{robot} 关节',
    'sharpa.col_actual': '实测 rad',
    'sharpa.col_target': '目标 rad',
    'sharpa.col_load_a': '负载电流 A',
    'sharpa.col_load_nm': '负载力矩 N·m',
    'sharpa.col_contact': '受阻',
    'sharpa.hit': '● 接触',
    'sharpa.glove_heading': 'MotorHand {dof} 轴位置阻抗力反馈',
    'sharpa.glove_heading_linear': 'MotorHand {dof} 轴电流前馈力反馈',
    'sharpa.col_axis': '轴',
    'sharpa.col_est_nm': '估算力矩 mN·m',
    'sharpa.logs_heading': '运行日志（{binary}）',
    'sharpa.logs_empty': '尚未启动控制会话。',
    'sharpa.side_left': '左手',
    'sharpa.side_right': '右手',
    'sharpa.viewer_left': '左：MotorHand {glove}{contact}',
    'sharpa.viewer_left_loading': '左：正在加载 MotorHand {glove}…',
    'sharpa.viewer_right_loading': '右：正在加载 {robot}…',
    'sharpa.viewer_right_ready': '右：{robot} · 就绪',
    'sharpa.viewer_force_tag': ' · 受力: {fingers}',
    'sharpa.viewer_demo_homing_stop': '右：{robot} · {kind}双端同步回零并关闭中…',
    'sharpa.viewer_demo_homing_takeover': '右：{robot} · {kind}双端同步回零待接管中…',
    'sharpa.viewer_demo_takeover': '右：{robot} · {kind}人手接管中{contact}',
    'sharpa.viewer_homed_hold': '右：{robot} · 双端已回零保位（请点人手接管 / Space）',
    'sharpa.viewer_demo_paused': '右：{robot} · {kind}已暂停保位（空格键接管）{stage}',
    'sharpa.viewer_demo_running': '右：{robot} · {kind}{stage}',
    'sharpa.viewer_right_status': '右：{robot} · {mode}{contact}',
    'sharpa.viewer_mode_homing': '双端同步回零待接管中…',
    'sharpa.viewer_mode_homed_hold': '双端已回零保位（请点人手接管 / Space）',
    'sharpa.viewer_mode_sim_sync': '仿真 Teleop 同步中',
    'sharpa.viewer_mode_real_sync': '真机实时同步中',
    'sharpa.viewer_mode_standby': '待命预览',
    'sharpa.status_demo_homing_stop': '{robot} · {kind}双端同步回零并关闭中… ({pct}%)',
    'sharpa.status_demo_homing_takeover': '{robot} · {kind}双端同步回零待接管… ({pct}%)',
    'sharpa.status_demo_takeover': '{robot} · {kind}人手接管中',
    'sharpa.status_homed_hold': '{robot} · 双端已回零保位 · 请点「人手接管」',
    'sharpa.status_demo_paused': '{robot} · {kind}已暂停保位（空格键接管）{stage}',
    'sharpa.status_demo_running': '{robot} · {kind}{stage}',
    'sharpa.status_homing_takeover': '{robot} · 双端同步回零待接管… ({pct}%)',
    'sharpa.status_role_sim': '仿真 Teleop',
    'sharpa.status_role_real': '真机力反馈',
    'sharpa.status_role_takeover': '人手接管中',
    'sharpa.status_role_replay': '回放中',
    'sharpa.status_rec_tag': ' · 录制中',
    'sharpa.status_stopped': '已停止 · {err}',
    'sharpa.status_standby': '待命 · {robot}',
    'sharpa.status_connected': '已连接就绪 · {robot}',
    'sharpa.status_missing_bin': '缺少 {binary}',
    'sharpa.msg_comm_failed': '控制通信失败：{err}',
    'sharpa.msg_discovering': '正在扫描在线 {robot} 设备…',
    'sharpa.msg_discovering_auto': '正在自动识别并连接在线灵巧手与串口…',
    'sharpa.msg_discovered_one': '已自动识别：{brief}',
    'sharpa.msg_auto_connected': '已自动连接：{brief}（当前默认电流前馈力反馈模式）',
    'sharpa.msg_discovered_many': '已识别到 {n} 台设备，请从下拉列表选择。',
    'sharpa.msg_discovered_none': '未检测到在线 {robot}，请检查线缆与供电，或点击「启动仿真」。',
    'sharpa.msg_demo_sim_resumed': '已恢复四动作循环仿真演示。',
    'sharpa.msg_demo_sim_paused': '仿真演示已暂停并保持当前位姿（不会失力），可点击「开始人手接管 (Space)」、「继续演示」或「同步回零并关闭」。',
    'sharpa.msg_demo_sim_started': '已通过双向求解链路启动四动作仿真演示；如需中途接管，请先点「暂停演示」保位再接管。',
    'sharpa.msg_demo_real_resumed': '已恢复真机四动作循环演示。',
    'sharpa.msg_demo_real_paused': '真机演示已暂停并保持当前位姿（不会失力），可点击「开始人手接管 (Space)」、「继续演示」或「同步回零并关闭」。',
    'sharpa.msg_demo_real_started': '已启动 WujiHand2 真机四动作循环演示；如需中途接管或同步回零退出，请先点「暂停演示」保位。',
    'sharpa.msg_home_takeover_req': '正在执行 WujiHand2 与 MotorHand 双端同步平滑回零并零位保位…',
    'sharpa.msg_home_takeover_ok': '双端正在同步平滑回零（约 1.8 秒），到位后将保持零位，准备好后再点「零位人手接管 (Space)」。',
    'sharpa.msg_home_stop_req': '正在执行 WujiHand2 与 MotorHand 双端同步平滑回零并关闭演示…',
    'sharpa.msg_home_stop_ok': '双端正在同步平滑回零（约 1.8 秒），到位后将自动安全关闭演示。',
    'sharpa.msg_servo_homing': '正在执行手套 2s 平滑伺服回零…',
    'sharpa.servo_blocked': '暂不可伺服回零',
    'sharpa.servo_blocked_title': '请检查手套连接、灵巧手状态及当前会话。',
    'sharpa.servo_glove': '手套伺服回零 (2s)',
    'sharpa.servo_dual': '双端伺服回零 · {robot}',
    'sharpa.servo_dual_title': '将真机 {robot} 与 MotorHand 手套回零，到位后灵巧手失能，手套卸力。',
    'sharpa.servo_confirm_dual': '确认让已连接的 {robot} 真机（{side}，序列号 {serial}）和 MotorHand {glove} 手套回零？\n本操作将停止当前会话，驱动两端回到零位，到位后灵巧手失能，手套卸力。\n请先清空运动区域，回零中可按 Esc 急停。',
    'sharpa.servo_busy': '伺服回零中…',
    'sharpa.servo_busy_title': '正在伺服回零，可按 Esc 急停。',
    'sharpa.servo_unconfirmed': '灵巧手失能和手套卸力未确认，请立即现场检查',
    'sharpa.servo_unknown': '待确认回零状态…',
    'sharpa.servo_unknown_title': '等待设备状态更新，可按 Esc 急停。',
    'sharpa.msg_rec_saved': '录制已停止并保存。',
    'sharpa.msg_select_traj': '请先录制并选择一条轨迹。',
    'sharpa.msg_pause_before_space': '请先点击「暂停演示」保持当前位姿不失力，再按 Space 开始接管。',
    'sharpa.msg_switching_task': '正在切换到「{label}」…',
    'sharpa.msg_switch_failed': '切换失败，请重试。',
    'sharpa.msg_switching_model': '正在切换手部自由度型号…',
    'sharpa.msg_switching_task_generic': '正在切换任务…',
    'sharpa.confirm_start_real': '即将{action}并开启真机位置阻抗力反馈{rec}。\n请确认机械手与手套周围安全，随时可按 Esc 安全停机。',
    'sharpa.confirm_start_real_linear': '即将{action}并开启真机 MIT 电流前馈力反馈{rec}。\n请确认机械手与手套周围安全，随时可按 Esc 安全停机。',
    'sharpa.confirm_action_switch': '停止当前仿真并启动 {robot} 真机',
    'sharpa.confirm_action_start': '启动 {robot} 真机',
    'sharpa.confirm_rec_suffix': '（同时录制轨迹）',
    'sharpa.confirm_real_demo': '即将{heading}（真机 WujiHand2 + 实物 MotorHand 16-DOF 外骨骼双向同步运动）。\n• 动作轮循：完全张开(含侧摆) → 四指依次对指 → 完全张开(含侧摆)再并拢(无侧摆) → 平行握拳\n• 中途如需人手接管或双端同步回零关闭，请先点「暂停演示」保持位姿不失力\n• 请确认机械手与手套周围安全，随时可按 Esc 安全停机。',
    'sharpa.confirm_real_demo_switch': '停止当前仿真并启动 WujiHand2 真机四动作循环演示',
    'sharpa.confirm_real_demo_start': '启动 WujiHand2 真机四动作循环演示',
    'sharpa.confirm_replay_sim': '即将启动 {robot} 仿真回放（仅驱动实物 MotorHand 手套跟随轨迹，不连真机灵巧手；随时按 Space 人手接管 / Esc 安全停机）：\n轨迹：{name}',
    'sharpa.confirm_replay_real': '即将启动 {robot} 真机回放（真机灵巧手 + 实物 MotorHand 同步运动；随时按 Space 接管 / Esc 安全停机）：\n轨迹：{name}',

    // 三个 Demo 统一的数据台显示方式与实时曲线文案
    'telemetry.view_label': '显示方式',
    'telemetry.view_aria': '选择数据台显示方式',
    'telemetry.mode_table': '表格显示',
    'telemetry.mode_angles': '角度曲线',
    'telemetry.mode_force': '力反馈曲线（仿真 vs 真机）',
    'finger.thumb': '拇指',
    'finger.index': '食指',
    'finger.middle': '中指',
    'finger.ring': '无名指',
    'finger.pinky': '小指',
    'chart.joint_scope': '分析对象',
    'chart.scope_all': '全部手指',
    'chart.group_fingers': '按手指查看',
    'chart.group_joints': '单关节对比分析',
    'chart.window': '时间窗',
    'chart.pause': '暂停',
    'chart.resume': '继续',
    'chart.clear': '清空',
    'chart.prev_joint': '上一个关节',
    'chart.next_joint': '下一个关节',
    'chart.dev_glove': 'MotorHand (16轴)',
    'chart.dev_wuji': 'WujiHand2 (20轴)',
    'chart.dev_sharpa': 'Sharpa WaveSE (22轴)',
    'chart.curve_input_deg': '实测/输入角 (°)',
    'chart.curve_sim_deg': '仿真角 (°)',
    'chart.curve_actual_deg': '实测角 (°)',
    'chart.curve_target_deg': '目标角 (°)',
    'chart.curve_sim_force': '仿真力反馈曲线（手套尺度）',
    'chart.curve_hw_resp': '真机响应曲线',
    'chart.curve_nominal_plan': '规划名义目标',
    'chart.curve_wuji_load': 'WujiHand2 / 仿真负载曲线',
    'chart.curve_sharpa_load': 'Sharpa WaveSE / 仿真负载曲线',
    'chart.curve_glove_resp': '手套真机响应曲线',
    'chart.raw_proj': '原始投影',
    'chart.short_sim': '仿真',
    'chart.short_real': '真机',
    'chart.delta': '差值 (真机 − 仿真)',
    'chart.hw_off': '真机未出力',
    'chart.legend_fingers_note': '手指颜色注释（点击可单独高亮）：',
    'chart.style_flex': '实线：掌指 / 腕掌屈伸',
    'chart.style_pip': '虚线：指间关节 (PIP/DIP/IP)',
    'chart.style_abd': '点线：侧摆 / 外展',
    'chart.tip_select_joint': '提示：在上方下拉框切换具体关节（或点 ◀ / ▶）即可同图精细对比该关节的仿真与真机曲线。',
    'chart.compare_hint_force': '当前单关节同图对比「仿真力反馈曲线」与「真机响应曲线」（可点 ◀ / ▶ 快速切换关节）。',
    'chart.compare_hint_angle': '当前单关节同图对比「实测/输入角」与「仿真/目标角」（可点 ◀ / ▶ 快速切换关节）。',
    'chart.waiting_data': '等待实时遥测帧…',
    'chart.waiting_current': '等待真机电机电流回包（开启力反馈后实时绘制）…',
    'chart.waiting_pad_force': '等待真机电机电流回包以计算指腹理论受力…',
    'chart.pane_angles': '关节角度曲线 (°)',
    'chart.pane_force': '力反馈对比曲线 (mN·m)',
    'chart.current_title_motor': '各关节真机电机电流曲线 (A)',
    'chart.current_title_hand_a': '{robot} 真机关节电流曲线 (A)',
    'chart.right_tab_current': '电机电流 (A)',
    'chart.right_tab_pad_force': '指腹理论力 (N)',
    'chart.current_actual': '实测电流',
    'chart.current_win_peak': '窗口峰值 |I|',
    'chart.current_summary': 'Σ|I| {sum} A · 峰值 {peak} A',
    'chart.current_hw_off': '真机未出力',
    'chart.pad_label': '指腹理论力',
    'chart.pad_proximal': '近节',
    'chart.pad_middle': '中节',
    'chart.pad_distal': '远节',
    'chart.pad_formula_tip': '纯机电理论计算：F = |I| · Kt / r_eff（Kt = 0.2971 N·m/A，16-DOF 闭链零位指腹中心力臂，未扣机械摩擦损耗）',
    'chart.pad_summary': '均值 {avg} N · 峰值 {peak} N',
    'chart.pad_force_val': '指腹理论力',
    'chart.pad_lever_arm': '闭链力臂 r_eff',
    'chart.pad_win_peak': '窗口峰值',
    'chart.pad_not_acting': '该轴不作用于此节指腹',
  },
};

export function t(key, vars = null, lang = currentLang) {
  const table = DICT[lang] || DICT.en;
  let template = table[key] ?? DICT.en[key] ?? key;
  if (vars && typeof vars === 'object') {
    template = template.replace(/\{(\w+)\}/g, (_, name) => (
      vars[name] === undefined || vars[name] === null ? '' : String(vars[name])
    ));
  }
  return template;
}

// ==================== Domain Catalog Translators ====================

const JOINT_LABELS_BY_LANG = {
  en: {
    thumb_cmc_flex: 'Thumb CMC Flex',
    thumb_cmc_abd: 'Thumb CMC Abd',
    thumb_mcp: 'Thumb MCP',
    thumb_ip: 'Thumb IP',
    index_mcp_flex: 'Index MCP Flex',
    index_pip: 'Index PIP/DIP',
    middle_mcp_flex: 'Middle MCP Flex',
    middle_pip: 'Middle PIP/DIP',
    ring_mcp_flex: 'Ring MCP Flex',
    ring_pip: 'Ring PIP/DIP',
    pinky_mcp_flex: 'Pinky MCP Flex',
    pinky_pip: 'Pinky PIP/DIP',
    index_mcp_abd: 'Index Abd',
    middle_mcp_abd: 'Middle Abd',
    ring_mcp_abd: 'Ring Abd',
    pinky_mcp_abd: 'Pinky Abd',
    index_dip: 'Index DIP',
    middle_dip: 'Middle DIP',
    ring_dip: 'Ring DIP',
    pinky_dip: 'Pinky DIP',
    thumb_mcp_abd: 'Thumb MCP Abd',
    pinky_cmc: 'Pinky CMC',
  },
  zh: {
    thumb_cmc_flex: '拇指腕掌屈伸',
    thumb_cmc_abd: '拇指腕掌外展',
    thumb_mcp: '拇指掌指',
    thumb_ip: '拇指指间',
    index_mcp_flex: '食指掌指屈伸',
    index_pip: '食指近端联动',
    middle_mcp_flex: '中指掌指屈伸',
    middle_pip: '中指近端联动',
    ring_mcp_flex: '无名指掌指屈伸',
    ring_pip: '无名指近端联动',
    pinky_mcp_flex: '小指掌指屈伸',
    pinky_pip: '小指近端联动',
    index_mcp_abd: '食指侧摆',
    middle_mcp_abd: '中指侧摆',
    ring_mcp_abd: '无名指侧摆',
    pinky_mcp_abd: '小指侧摆',
    index_dip: '食指远端指间',
    middle_dip: '中指远端指间',
    ring_dip: '无名指远端指间',
    pinky_dip: '小指远端指间',
    thumb_mcp_abd: '拇指掌指侧摆',
    pinky_cmc: '小指腕掌',
  },
};

const JOINT_LABELS_SHORT_ZH = {
  thumb_cmc_flex: '拇指CMC屈伸',
  thumb_cmc_abd: '拇指CMC外展',
  thumb_mcp: '拇指MCP',
  thumb_ip: '拇指IP',
  index_mcp_flex: '食指MCP',
  index_pip: '食指PIP',
  middle_mcp_flex: '中指MCP',
  middle_pip: '中指PIP',
  ring_mcp_flex: '无名指MCP',
  ring_pip: '无名指PIP',
  pinky_mcp_flex: '小指MCP',
  pinky_pip: '小指PIP',
  index_mcp_abd: '食指侧摆',
  middle_mcp_abd: '中指侧摆',
  ring_mcp_abd: '无名指侧摆',
  pinky_mcp_abd: '小指侧摆',
  index_dip: '食指DIP',
  middle_dip: '中指DIP',
  ring_dip: '无名指DIP',
  pinky_dip: '小指DIP',
  thumb_mcp_abd: '拇指MCP侧摆',
  pinky_cmc: '小指CMC',
};

export function jointLabel(jointKey, {compact = false, lang = currentLang} = {}) {
  if (lang === 'zh') {
    return (compact ? JOINT_LABELS_SHORT_ZH[jointKey] : JOINT_LABELS_BY_LANG.zh[jointKey]) || jointKey;
  }
  return JOINT_LABELS_BY_LANG.en[jointKey] || jointKey;
}

const GRASP_ASSET_LABELS_EN = {
  none: 'None',
  official_sponge: 'Sponge',
  official_rubber_duck: 'Rubber Duck',
  official_pear: 'Pear',
  official_cola_can: 'Cola Can',
  official_jar: 'Glass Jar',
};

export function graspAssetLabel(kind, fallback = '', lang = currentLang) {
  if (lang === 'en' && GRASP_ASSET_LABELS_EN[kind]) {
    return GRASP_ASSET_LABELS_EN[kind];
  }
  if (kind === 'none') return t('grasp.none', null, lang);
  return fallback || GRASP_ASSET_LABELS_EN[kind] || kind;
}

const TABLETOP_TASK_LABELS_EN = {
  shape_box: 'Shape Matching Board',
  midi: 'MIDI Keyboard',
  hammer_assembly: 'Hammer Assembly',
};

export function tabletopTaskLabel(taskId, fallback = '', lang = currentLang) {
  if (lang === 'en' && TABLETOP_TASK_LABELS_EN[taskId]) {
    return TABLETOP_TASK_LABELS_EN[taskId];
  }
  return fallback || TABLETOP_TASK_LABELS_EN[taskId] || taskId;
}

const DEMO_STAGE_EN = {
  '1/4 张手展开': '1/4 Open and Spread',
  '2/4 四指依次屈伸': '2/4 Flex and Extend Each Finger',
  '3/4 合拢抓握': '3/4 Close to Grasp',
  '4/4 保持后松开': '4/4 Hold and Release',
  '1/4 手掌完全张开（含侧摆）': '1/4 Full Open (w/ Splay)',
  '2/4 四指依次对指 · 食指': '2/4 Sequential Pinch · Index',
  '2/4 四指依次对指 · 中指': '2/4 Sequential Pinch · Middle',
  '2/4 四指依次对指 · 无名指': '2/4 Sequential Pinch · Ring',
  '2/4 四指依次对指 · 小指': '2/4 Sequential Pinch · Pinky',
  '3/4 完全张开（含侧摆）': '3/4 Full Open (w/ Splay)',
  '3/4 手指并拢（无侧摆）': '3/4 Fingers Closed (No Splay)',
  '4/4 握拳': '4/4 Fist',
  '4/4 握拳 · 展开': '4/4 Fist · Release',
  '双端同步回零中…': 'Dual Sync Homing…',
  '双端同步回零待接管…': 'Dual Sync Homing for Takeover…',
  '双端已回零保位 · 等待人手接管': 'Dual Homed Hold · Ready for Takeover',
};

export function translateDemoStage(stage, lang = currentLang) {
  if (!stage || lang === 'zh') return stage || '';
  return DEMO_STAGE_EN[stage] || translateBackendText(stage, lang);
}

// ==================== Dynamic Backend Status Translation ====================

const EXACT_EN = {
  // Axis states
  '在线': 'Online',
  '缺失或过期': 'Missing/Stale',
  '路由错误': 'Route Error',
  // Wrist / tracking states
  '固定腕部': 'Fixed Wrist',
  '本地调试': 'Local Debug',
  '等待定位': 'Awaiting Pose',
  '等待腕部定位': 'Awaiting Wrist Pose',
  '等待右腕追踪': 'Awaiting Right Wrist',
  '等待头显位姿数据': 'Awaiting Headset Pose',
  '等待头显接入': 'Waiting for Headset',
  '右腕跟踪中': 'Right Wrist Tracking',
  '右腕已连接': 'Right Wrist Connected',
  '右腕已连接，请对齐参考姿态': 'Right Wrist Connected — Align Pose',
  '虚实重合标定中': 'AR Overlap Calibrating',
  '头显未报告右手柄': 'No right controller reported',
  '头显只报告右手光学追踪': 'Optical hand tracking only',
  '右侧输入没有可用的握持位姿': 'No controller grip pose',
  '头显未报告右手': 'No right hand reported',
  '手柄位置未被追踪': 'Controller position untracked',
  '头显未收到有效 6DoF 位姿': 'No valid 6DoF pose from headset',
  '手腕保持': 'Wrist Hold',
  '自由空间': 'Free Space',
  '魔方': 'Cube',
  '抓握物体': 'Grasp Object',
  '掌心球': 'Palm Ball',
  '桌面': 'Table',
  '形状配对板': 'Shape Matching Board',
  'MIDI 电子琴': 'MIDI Keyboard',
  '装配锤子': 'Hammer Assembly',
  // LAN kinds
  '有线局域网': 'Wired LAN',
  '局域网': 'LAN',
  'Wi-Fi': 'Wi-Fi',
  // Feedback & control messages
  '等待控制进程': 'Waiting for control process',
  '仿真反馈预览 · 真机出力关闭': 'Sim feedback preview · Hardware torque off',
  '力反馈未启用 · 等待手套采集和仿真接触帧': 'Force feedback off · Waiting for glove & contact frames',
  '力反馈待下发': 'Force feedback ready',
  '力反馈关闭': 'Force feedback off',
  '仅位置采集': 'Position reading only',
  '串口已断开 · 等待重新连接': 'Serial disconnected · Reconnecting',
  '串口已打开 · 等待电机位置回包': 'Serial open · Waiting for motor packets',
  '网关已重连 · 请重新标零': 'Gateway reconnected · Re-zero required',
  '标零中 · 真机出力关闭': 'Zeroing · Hardware torque off',
  '正在切换任务…': 'Switching task…',
  '自动顶限位回零中 · 切勿佩戴在人手上': 'Auto limit homing · Do NOT wear glove',
  '自动顶限位回零完成 · 零位已保存': 'Auto limit homing complete · Zero saved',
  '已请求启用 · 等待有效手套数据': 'Requested · Waiting for valid glove data',
  '已请求启用 · 等待有效手套和仿真接触帧': 'Requested · Waiting for glove & contact frames',
  '已请求启用 · 正在检查连续帧': 'Requested · Checking frame continuity',
  '暂停提交力反馈 · 电机报警或路由不符': 'Force feedback paused · Motor alarm or route mismatch',
  '电机报警或路由不符': 'Motor alarm or route mismatch',
  // AR / Pivot calibration
  '虚实重合标定中：把真实右手手套伸进眼前虚拟手重合，按【左手扳机】确认保存': 'AR overlap calibrating: align real glove inside virtual hand, press [Left Trigger] to save',
  '已取消虚实重合标定': 'AR overlap calibration cancelled',
  '已取消动作标定': 'Motion calibration cancelled',
  '当前未处于动作标定状态': 'Not currently in motion calibration',
  '等待头显右手柄有效 6DoF 位姿，请先在头显中进入场景': 'Waiting for right controller 6DoF pose — enter the headset scene first',
  '头显参考空间已重置，请重新开始动作标定': 'Headset reference space reset — restart motion calibration',
  '已重置手柄偏移并保存': 'Controller offset reset and saved',
  '已清除标定': 'Calibration cleared',
  // VR connect responses
  '本机未安装 adb。': 'adb is not installed on this PC.',
  '本机未安装 adb。请先执行 sudo apt update && sudo apt install -y adb（或使用下方 Wi-Fi 无线直连）。': 'adb is not installed on this PC. Run "sudo apt update && sudo apt install -y adb" or use Wi-Fi Direct below.',
  '本机未安装 adb，无线 ADB 需要先安装 adb（或直接使用下方 Wi-Fi HTTPS 地址）。': 'adb is not installed — install adb for Wireless ADB or use the Wi-Fi HTTPS URL below.',
  '检测到 Quest 已插 USB，但 ADB 未识别：请确认头显已开启开发者模式并在头显内允许「USB 调试」。': 'Quest USB detected, but ADB cannot see it: enable Developer Mode and allow "USB Debugging" in the headset.',
  '未检测到 Quest 头显：请用 USB-C 数据线连接本机，并在头显内点击「允许 USB 调试」。': 'No Quest headset detected: connect via USB-C and allow "USB Debugging" in the headset.',
  '请输入 Quest 头显的局域网 IP（例如 192.168.111.88）': 'Enter the Quest headset LAN IP (e.g. 192.168.111.88).',
  '请输入合法的 IPv4 地址（可选 :端口，默认 5555）': 'Enter a valid IPv4 address (optional :port, default 5555).',
  '请先通过 USB 连接已授权的 Quest 头显，再开启无线 ADB。': 'Connect an authorized Quest headset via USB first before enabling Wireless ADB.',
  // Sharpa / Wuji service messages
  '请先手动停止当前 Sharpa 演示，再启动或切换任务': 'Stop the current Sharpa demo before starting another session or switching tasks.',
  '演示机型与当前会话不匹配，请重新选择': 'The demo model does not match this session. Select the device again.',
  'Sharpa 演示仅支持右手与 16 轴手套': 'The Sharpa demo requires a right hand and a 16-axis glove.',
  '请确认 Sharpa 右手已失能，并重新识别真机和手套后再启动演示': 'Verify that the Sharpa right hand is disabled and rediscover the hand and glove before starting the demo.',
  '请先停止当前设备会话，再启动纯仿真演示': 'Stop the current device session before starting the virtual demo.',
  'Sharpa 请使用全局双端伺服回零': 'Use the main dual servo home button for Sharpa.',
  '请核对当前演示会话后再操作': 'Check the current demo session before continuing.',
  '演示状态切换未确认，请检查当前状态': 'The demo state change was not confirmed. Check the current state.',
  '仅可在当前 Sharpa 仿真演示的人手接管阶段调整虚拟手套': 'Take over the current Sharpa simulation demo to adjust the virtual glove.',
  '接管状态已变化，已停止虚拟手套动作': 'Control changed. The virtual glove input has stopped.',
  '虚拟输入仅适用于离线仿真和虚拟手套': 'Virtual inputs require an offline simulation and a virtual glove.',
  '未知虚拟手势': 'Unknown virtual gesture.',
  '虚拟手套角度必须有限': 'Virtual glove angles must be finite.',
  '回零目标已变化或尚未就绪，请核对当前连接后重试': 'The homing target changed or is not ready. Check the connection and try again.',
  '控制权请求参数无效': 'Invalid control request.',
  '会话已变化或控制状态过期，请核对当前状态后再操作': 'The session changed or the status expired. Check the current state before continuing.',
  '控制权切换未确认，请核对当前状态后再操作': 'The control change was not confirmed. Check the current state before continuing.',
  '双端回零需要明确确认当前真机和手套型号': 'Confirm the connected hand and glove model before homing both devices.',
  '双端回零已取消或会话已变化': 'Dual homing was cancelled or the session changed.',
  '控制会话已退出，双端回零已取消': 'The control session ended. Dual homing was cancelled.',
  '双端回零超时': 'Dual homing timed out',
  '等待原生进程停机超时': 'Timed out waiting for the controller to stop',
  '双端伺服回零完成，灵巧手已失能，手套已卸力': 'Dual servo homing completed. The hand is disabled and the glove has released torque.',
  '已停止仿真并执行手套回零': 'Simulation stopped and glove homing completed.',
  '手套回零已取消': 'Glove homing cancelled.',
  '手套回零中断，未确认完成': 'Glove homing was interrupted. Completion was not confirmed.',
  '已停止真机链路并完成 2s 自动伺服回零': 'Hardware session stopped and 2s auto servo homing completed.',
  '缺少 sharpa_teleop/.pixi 或 scene_fk_worker.py': 'Missing sharpa_teleop/.pixi or scene_fk_worker.py',
  '3D FK 工作进程启动无响应': '3D FK worker failed to respond on startup',
  '3D FK 工作进程初始化失败': '3D FK worker initialization failed',
};

function translateObjectList(raw) {
  return raw
    .split('、')
    .map((item) => EXACT_EN[item.trim()] || item.trim())
    .join(', ');
}

function translateSegment(seg) {
  const s = seg.trim();
  if (!s) return '';
  if (EXACT_EN[s]) return EXACT_EN[s];

  let m;
  if ((m = s.match(/^报警\s+(.+)$/))) return `Alarm ${m[1]}`;
  if ((m = s.match(/^掌部接触(.+)$/))) return `Palm Contact: ${translateObjectList(m[1])}`;
  if ((m = s.match(/^接触(.+)$/))) return `Contact: ${translateObjectList(m[1])}`;
  if ((m = s.match(/^(\d+)\s*轴受阻$/))) return `${m[1]} axes loaded`;
  if ((m = s.match(/^(\d+)\s*轴伸展受阻$/))) return `${m[1]} ext. loaded`;
  if (s === '掌部触觉提示') return 'Palm haptic';
  if (s === 'MIT 指令已提交') return 'MIT commands active';
  if (s === 'MIT 力矩已提交') return 'MIT torque active';
  if ((m = s.match(/^(\d+)\s*轴接触$/))) return `${m[1]} axes in contact`;
  if ((m = s.match(/^(\d+)\s*轴叠加位置项$/))) return `${m[1]} pos-comp`;
  if ((m = s.match(/^已到位\s*(\d+\/\d+)\s*轴（按停止可急停）$/))) return `${m[1]} axes reached (Stop to abort)`;
  if ((m = s.match(/^正在切换手部型号至\s*(.+?)…$/))) return `Switching hand model to ${m[1]}…`;
  if ((m = s.match(/^保护已卸力$/))) return 'Safety disarmed';
  if ((m = s.match(/^先停止再重新启用$/))) return 'Stop then re-enable';
  if ((m = s.match(/^暂停提交力反馈$/))) return 'Force feedback paused';
  return s;
}

export function translateBackendText(text, lang = currentLang) {
  if (!text || lang === 'zh') return text || '';
  const raw = String(text);
  if (EXACT_EN[raw]) return EXACT_EN[raw];
  if (DEMO_STAGE_EN[raw]) return DEMO_STAGE_EN[raw];

  let m;
  const unconfirmed = t('sharpa.servo_unconfirmed', null, 'zh');
  if (raw.endsWith(unconfirmed)) {
    const cause = raw.slice(0, -unconfirmed.length).replace(/。$/, '');
    const warning = t('sharpa.servo_unconfirmed', null, 'en');
    return cause ? `${translateBackendText(cause, lang)}. ${warning}` : warning;
  }
  if (raw.startsWith('Sharpa启动预检未通过')) {
    return raw.replace('Sharpa启动预检未通过，本次未使能或回零', 'Sharpa preflight failed. No enable or homing command was issued')
      .replace('Sharpa SDK报告报警:', 'Sharpa SDK alarm')
      .replaceAll('拇指腕掌侧摆', 'thumb CMC abduction/adduction')
      .replaceAll('拇指掌指侧摆', 'thumb MCP abduction/adduction')
      .replaceAll('（模型范围 ', ' (model range ').replaceAll(' 至 ', ' to ')
      .replaceAll('）', ')').replaceAll('，', ', ');
  }
  if ((m = raw.match(/^进程异常退出 \((-?\d+)\)$/))) return `Controller exited unexpectedly (${m[1]})`;
  if ((m = raw.match(/^双端回零未完成，进程退出码 (-?\d+)$/))) return `Dual homing did not finish (exit code ${m[1]})`;
  if ((m = raw.match(/^手动伺服回零完成：(\d+\/\d+) 轴已归零并卸力（([\d.]+)s）$/))) {
    return `Servo homing completed. ${m[1]} axes homed and torque released (${m[2]}s).`;
  }
  if ((m = raw.match(/^手套已在零位附近（(\d+\/\d+) 轴在线），已确认卸力$/))) {
    return `Glove already near zero (${m[1]} axes online). Torque release confirmed.`;
  }
  if ((m = raw.match(/^虚实重合标定已保存！杆臂\s*(.+)$/))) {
    return `AR overlap calibration saved! Lever ${m[1]}`;
  }
  if ((m = raw.match(/^虚实重合标定已应用！杆臂\s*(.+)$/))) {
    return `AR overlap calibration applied! Lever ${m[1]}`;
  }
  if ((m = raw.match(/^手柄与虚拟手距离过大（(.+?)），请先将真实手套与虚拟手重合$/))) {
    return `Controller-to-hand distance too large (${m[1]}); overlap real glove with virtual hand first`;
  }
  if ((m = raw.match(/^标定完成并已保存：(.+?)\s*·\s*残差\s*(.+)$/))) {
    return `Calibration saved: ${m[1]} · RMS ${m[2]}`;
  }
  if ((m = raw.match(/^标定已应用：偏移\s*(.+?)\s*·\s*残差\s*(.+)$/))) {
    return `Calibration applied: offset ${m[1]} · RMS ${m[2]}`;
  }
  if ((m = raw.match(/^已通过 ADB 连接头显（(.+?)）并自动打开\s*(.+?)，请在头显内点击「进入头显场景」。$/))) {
    return `Connected to headset (${m[1]}) via ADB and opened ${m[2]}. Click "Enter VR Scene" inside the headset.`;
  }
  if ((m = raw.match(/^端口转发已建立（(.+?)），但自动拉起浏览器失败：(.+)$/))) {
    return `Port forwarding ready (${m[1]}), but auto-launching browser failed: ${m[2]}`;
  }
  if ((m = raw.match(/^ADB 端口转发失败：(.+)$/))) {
    return `ADB port forwarding failed: ${m[1]}`;
  }
  if ((m = raw.match(/^未找到序列号为\s*(.+?)\s*的头显设备$/))) {
    return `Headset with serial ${m[1]} not found`;
  }
  if ((m = raw.match(/^头显（(.+?)）尚未授权 USB 调试：请戴上头显点击「始终允许来自这台计算机」后再点一次连接。$/))) {
    return `Headset (${m[1]}) USB debugging unauthorized: allow "Always allow from this computer" in the headset and retry.`;
  }
  if ((m = raw.match(/^头显（(.+?)）当前状态为\s*(.+?)，请重插 USB 线或唤醒头显后重试。$/))) {
    return `Headset (${m[1]}) state is ${m[2]}; reconnect USB or wake headset and retry.`;
  }
  if ((m = raw.match(/^连接\s*(.+?)\s*超时，请确认头显与本机在同一 Wi-Fi 且已开启无线 ADB。$/))) {
    return `Timed out connecting to ${m[1]} — ensure headset is on the same Wi-Fi with Wireless ADB enabled.`;
  }
  if ((m = raw.match(/^无线 ADB 连接失败（(.+?)）：(.+)$/))) {
    return `Wireless ADB connection failed (${m[1]}): ${m[2]}`;
  }
  if ((m = raw.match(/^开启无线 ADB 失败：(.+)$/))) {
    return `Failed to enable Wireless ADB: ${m[1]}`;
  }
  if ((m = raw.match(/^未找到\s*(.+?)\s*标零文件，请先在固定腕部页完成标零$/))) {
    return `Zero calibration file for ${m[1]} not found — calibrate zero on Fixed-Wrist Grasp first.`;
  }
  if ((m = raw.match(/^检测到多台\s*(.+?)，请先在页面下拉选择目标设备$/))) {
    return `Multiple ${m[1]} devices detected — select one from the dropdown.`;
  }
  if ((m = raw.match(/^网口未检测到在线\s*(.+?)，请检查网线\/供电后重试$/))) {
    return `No online ${m[1]} detected on Ethernet — check cable/power and retry.`;
  }
  if ((m = raw.match(/^生成局域网 HTTPS 证书失败：(.+)$/))) {
    return `Failed to generate LAN HTTPS certificate: ${m[1]}`;
  }
  if ((m = raw.match(/^系统未安装 openssl，无法自动启用局域网 HTTPS$/))) {
    return 'openssl is not installed — cannot enable LAN HTTPS automatically.';
  }

  // Fallback: translate composite "A · B · C" messages segment by segment
  if (raw.includes(' · ')) {
    return raw.split(' · ').map(translateSegment).join(' · ');
  }
  return translateSegment(raw);
}

// ==================== DOM Binding Helpers ====================

export function updateLangToggleUI(root = document, lang = currentLang) {
  if (!root || typeof root.querySelectorAll !== 'function') return;
  for (const btn of root.querySelectorAll('#lang-toggle')) {
    btn.dataset.lang = lang;
    btn.setAttribute('title', t('lang.toggle_title', null, lang));
    btn.setAttribute('aria-label', t('lang.toggle_aria', null, lang));
    for (const opt of btn.querySelectorAll('[data-lang-opt]')) {
      opt.classList.toggle('active', opt.dataset.langOpt === lang);
    }
  }
}

export function applyStaticI18n(root = document, lang = currentLang) {
  if (!root || typeof root.querySelectorAll !== 'function') return;
  if (root === document && document.documentElement) {
    document.documentElement.lang = lang === 'zh' ? 'zh-CN' : 'en';
  }
  for (const el of root.querySelectorAll('[data-i18n]')) {
    const key = el.dataset.i18n;
    if (key) el.textContent = t(key, null, lang);
  }
  for (const el of root.querySelectorAll('[data-i18n-html]')) {
    const key = el.dataset.i18nHtml;
    if (key) el.innerHTML = t(key, null, lang);
  }
  for (const el of root.querySelectorAll('[data-i18n-title]')) {
    const key = el.dataset.i18nTitle;
    if (key) el.setAttribute('title', t(key, null, lang));
  }
  for (const el of root.querySelectorAll('[data-i18n-placeholder]')) {
    const key = el.dataset.i18nPlaceholder;
    if (key) el.setAttribute('placeholder', t(key, null, lang));
  }
  for (const el of root.querySelectorAll('[data-i18n-aria]')) {
    const key = el.dataset.i18nAria;
    if (key) el.setAttribute('aria-label', t(key, null, lang));
  }
  updateLangToggleUI(root, lang);
}

export function initLangToggle(root = document) {
  if (!root || typeof root.querySelectorAll !== 'function') return;
  applyStaticI18n(root, currentLang);
  for (const btn of root.querySelectorAll('#lang-toggle')) {
    if (btn.dataset.langBound === '1') continue;
    btn.dataset.langBound = '1';
    btn.addEventListener('click', () => {
      toggleLang();
    });
  }
  if (typeof window !== 'undefined' && !window.__superdexStaticI18nBound) {
    window.__superdexStaticI18nBound = true;
    onLangChange((lang) => applyStaticI18n(document, lang));
  }
}
