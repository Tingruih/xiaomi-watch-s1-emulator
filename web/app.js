'use strict';

(() => {
  const token = document.querySelector('meta[name="emulator-token"]').content;
  const PANEL = 466;

  const els = {
    statusDot: document.getElementById('status-dot'),
    statusText: document.getElementById('status-text'),
    metricSim: document.getElementById('metric-sim'),
    metricSpeed: document.getElementById('metric-speed'),
    errorBar: document.getElementById('error-bar'),
    btnPause: document.getElementById('btn-pause'),
    btnRealtime: document.getElementById('btn-realtime'),
    btnSyncTime: document.getElementById('btn-sync-time'),
    btnReboot: document.getElementById('btn-reboot'),
    btnDtap: document.getElementById('btn-dtap'),
    watchRig: document.getElementById('watch-rig'),
    screen: document.getElementById('screen'),
    overlay: document.getElementById('screen-overlay'),
    overlayText: document.getElementById('overlay-text'),
    periphSummary: document.getElementById('periph-summary'),
    socSlider: document.getElementById('soc-slider'),
    socVal: document.getElementById('soc-val'),
    mvVal: document.getElementById('mv-val'),
    chkCharging: document.getElementById('chk-charging'),
    selChargePhase: document.getElementById('sel-charge-phase'),
    chkGnss: document.getElementById('chk-gnss'),
    notifyForm: document.getElementById('notify-form'),
    notifyApp: document.getElementById('notify-app'),
    notifyTitle: document.getElementById('notify-title'),
    notifyText: document.getElementById('notify-text'),
    chkNotifyWake: document.getElementById('chk-notify-wake'),
    bootCfgSummary: document.getElementById('boot-cfg-summary'),
    selScreenSec: document.getElementById('sel-screen-sec'),
    chkAod: document.getElementById('chk-aod'),
    btnApplyBoot: document.getElementById('btn-apply-boot'),
    logView: document.getElementById('log-view'),
    btnClearLogs: document.getElementById('btn-clear-logs'),
    cmdForm: document.getElementById('cmd-form'),
    cmdInput: document.getElementById('cmd-input'),
  };

  const ctx = els.screen.getContext('2d');

  const state = {
    frameId: -1,
    logRev: -1,
    logs: [],
    filter: 'all',
    userPaused: false,
    realtime: true,
    vibrationSeq: 0,
    draggingSoc: false,
    bootConfigSynced: false,
    cmdHistory: [],
    cmdHistIdx: -1,
  };

  async function post(path, body = {}) {
    const res = await fetch(path, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        'X-Emulator-Token': token,
      },
      body: JSON.stringify(body),
    });
    if (!res.ok) {
      const msg = await res.text();
      if (msg) {
        els.errorBar.textContent = msg;
        els.errorBar.hidden = false;
      }
    }
  }

  // ---- Touch screen ----
  let pointerDown = false;
  let lastMoveTs = 0;

  function canvasCoords(e) {
    const rect = els.screen.getBoundingClientRect();
    return {
      x: Math.round(((e.clientX - rect.left) * PANEL) / rect.width),
      y: Math.round(((e.clientY - rect.top) * PANEL) / rect.height),
    };
  }

  els.screen.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    pointerDown = true;
    els.screen.setPointerCapture(e.pointerId);
    post('/api/touch', { ev: 'down', ...canvasCoords(e) });
  });

  els.screen.addEventListener('pointermove', (e) => {
    if (!pointerDown) return;
    const now = performance.now();
    if (now - lastMoveTs < 35) return;
    lastMoveTs = now;
    post('/api/touch', { ev: 'move', ...canvasCoords(e) });
  });

  function endTouch(e) {
    if (!pointerDown) return;
    pointerDown = false;
    post('/api/touch', { ev: 'up', ...canvasCoords(e) });
  }

  els.screen.addEventListener('pointerup', endTouch);
  els.screen.addEventListener('pointercancel', endTouch);

  // ---- Hardware buttons K1 / K2 ----
  document.querySelectorAll('.hw-key').forEach((btn) => {
    const key = btn.dataset.key;
    let active = false;

    const release = () => {
      if (!active) return;
      active = false;
      btn.classList.remove('pressed');
      post('/api/button', { key, ev: 'up' });
    };

    btn.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      active = true;
      btn.setPointerCapture(e.pointerId);
      btn.classList.add('pressed');
      post('/api/button', { key, ev: 'down' });
    });
    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointercancel', release);
  });

  const heldKeys = new Set();
  const keyMap = { '1': 'k1', '2': 'k2' };

  window.addEventListener('keydown', (e) => {
    if (e.repeat) return;
    const tag = e.target.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
    const key = keyMap[e.key];
    if (!key) return;
    heldKeys.add(key);
    const btn = document.querySelector(`.hw-key[data-key="${key}"]`);
    if (btn) btn.classList.add('pressed');
    post('/api/button', { key, ev: 'down' });
  });

  window.addEventListener('keyup', (e) => {
    const key = keyMap[e.key];
    if (!key || !heldKeys.has(key)) return;
    heldKeys.delete(key);
    const btn = document.querySelector(`.hw-key[data-key="${key}"]`);
    if (btn) btn.classList.remove('pressed');
    post('/api/button', { key, ev: 'up' });
  });

  // ---- Topbar & stage controls ----
  els.btnDtap.addEventListener('click', () => post('/api/doubletap'));

  els.btnPause.addEventListener('click', () => {
    post('/api/control', { action: state.userPaused ? 'resume' : 'pause' });
  });

  els.btnRealtime.addEventListener('click', () => {
    post('/api/control', { action: 'realtime', enabled: !state.realtime });
  });

  els.btnSyncTime.addEventListener('click', () => {
    post('/api/control', { action: 'sync_time' });
  });

  els.btnReboot.addEventListener('click', () => {
    post('/api/control', { action: 'reboot' });
  });

  // ---- Power & peripherals ----
  els.socSlider.addEventListener('input', () => {
    state.draggingSoc = true;
    els.socVal.textContent = els.socSlider.value;
  });

  els.socSlider.addEventListener('change', () => {
    state.draggingSoc = false;
    post('/api/power', { soc: Number(els.socSlider.value) });
  });

  els.chkCharging.addEventListener('change', () => {
    const on = els.chkCharging.checked;
    els.selChargePhase.disabled = !on;
    post('/api/power', { charging: on });
  });

  els.selChargePhase.addEventListener('change', () => {
    post('/api/power', { phase: Number(els.selChargePhase.value) });
  });

  els.chkGnss.addEventListener('change', () => {
    post('/api/gnss', { enabled: els.chkGnss.checked });
  });

  // ---- Notification form ----
  els.notifyForm.addEventListener('submit', (e) => {
    e.preventDefault();
    post('/api/notify', {
      app_name: els.notifyApp.value,
      title: els.notifyTitle.value,
      text: els.notifyText.value,
      auto_wake: els.chkNotifyWake.checked,
    });
  });

  // ---- Boot display config ----
  els.btnApplyBoot.addEventListener('click', () => {
    post('/api/control', {
      action: 'reboot',
      screen_seconds: Number(els.selScreenSec.value),
      aod: els.chkAod.checked,
    });
  });

  // ---- Logs & Monitor command bar ----
  const tagLabels = {
    cmd: 'CMD',
    fw: 'FW',
    event: 'EV',
    monitor: 'MON',
    sys: 'SYS',
    error: 'ERR',
  };

  function matchFilter(entry) {
    if (state.filter === 'all') return true;
    if (state.filter === 'cmd') return entry.kind === 'cmd' || entry.kind === 'monitor';
    if (state.filter === 'fw') return entry.kind === 'fw';
    if (state.filter === 'event') return entry.kind === 'event' || entry.kind === 'sys' || entry.kind === 'error';
    return true;
  }

  function renderLogs() {
    const el = els.logView;
    const atBottom = el.scrollTop + el.clientHeight >= el.scrollHeight - 16;
    const frag = document.createDocumentFragment();

    for (const entry of state.logs) {
      if (!matchFilter(entry)) continue;
      const row = document.createElement('div');
      row.className = `log-line kind-${entry.kind}`;

      const ts = document.createElement('span');
      ts.className = 'log-ts';
      ts.textContent = entry.ts;

      const tag = document.createElement('span');
      tag.className = 'log-tag';
      tag.textContent = entry.kind === 'cmd' ? '>' : (tagLabels[entry.kind] || entry.kind.toUpperCase());

      const text = document.createElement('span');
      text.className = 'log-text';
      text.textContent = entry.text;
      if (entry.count > 1) {
        const cnt = document.createElement('span');
        cnt.className = 'log-count';
        cnt.textContent = `×${entry.count}`;
        text.appendChild(cnt);
      }

      row.append(ts, tag, text);
      frag.appendChild(row);
    }

    el.replaceChildren(frag);
    if (atBottom) el.scrollTop = el.scrollHeight;
  }

  document.querySelectorAll('.tab').forEach((tab) => {
    tab.addEventListener('click', () => {
      document.querySelectorAll('.tab').forEach((t) => t.classList.remove('active'));
      tab.classList.add('active');
      state.filter = tab.dataset.filter;
      renderLogs();
    });
  });

  els.btnClearLogs.addEventListener('click', () => post('/api/logs/clear'));

  els.cmdForm.addEventListener('submit', (e) => {
    e.preventDefault();
    const cmd = els.cmdInput.value.trim();
    if (!cmd) return;
    state.cmdHistory.push(cmd);
    state.cmdHistIdx = state.cmdHistory.length;
    els.cmdInput.value = '';
    post('/api/command', { cmd });
  });

  els.cmdInput.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowUp' && state.cmdHistory.length) {
      e.preventDefault();
      state.cmdHistIdx = Math.max(0, state.cmdHistIdx - 1);
      els.cmdInput.value = state.cmdHistory[state.cmdHistIdx];
    } else if (e.key === 'ArrowDown' && state.cmdHistory.length) {
      e.preventDefault();
      state.cmdHistIdx = Math.min(state.cmdHistory.length, state.cmdHistIdx + 1);
      els.cmdInput.value = state.cmdHistory[state.cmdHistIdx] || '';
    }
  });

  // ---- Polling loop ----
  function triggerVibration() {
    els.watchRig.classList.remove('vibrate');
    void els.watchRig.offsetWidth;
    els.watchRig.classList.add('vibrate');
  }

  async function poll() {
    try {
      const res = await fetch(`/api/state?rev=${state.logRev}`);
      if (!res.ok) throw new Error('state fetch failed');
      const s = await res.json();

      els.statusDot.className = `dot ${s.phase}`;
      let statusLabel = s.status;
      if (s.user_paused) statusLabel = '已暫停';
      else if (s.pace_paused) statusLabel += '（同步實時）';
      els.statusText.textContent = statusLabel;

      els.metricSim.textContent = s.sim.toFixed(1);
      els.metricSpeed.textContent = s.speed === null ? '—' : s.speed.toFixed(2);

      if (s.error) {
        els.errorBar.textContent = s.error;
        els.errorBar.hidden = false;
      } else {
        els.errorBar.hidden = true;
      }

      state.userPaused = s.user_paused;
      els.btnPause.textContent = s.user_paused ? '繼續' : '暫停';
      els.btnPause.classList.toggle('active', s.user_paused);

      state.realtime = s.realtime;
      els.btnRealtime.classList.toggle('active', s.realtime);

      if (!state.draggingSoc) {
        els.socSlider.value = s.battery_soc;
        els.socVal.textContent = s.battery_soc;
      }
      els.mvVal.textContent = s.battery_mv;
      els.chkCharging.checked = s.charging;
      els.selChargePhase.disabled = !s.charging;
      els.selChargePhase.value = String(s.charge_phase);

      els.chkGnss.disabled = !s.gnss_available;
      els.chkGnss.checked = s.gnss_nmea;

      const tags = [];
      if (s.wifi_available) tags.push('Wi-Fi');
      if (s.gnss_available) tags.push('GNSS');
      els.periphSummary.textContent = tags.length ? tags.join(' · ') : '';

      const secLabel = s.screen_seconds === 0 ? '原廠' : `${s.screen_seconds} 秒`;
      els.bootCfgSummary.textContent = `亮屏 ${secLabel} · AOD ${s.aod ? '開' : '關'}`;
      if (!state.bootConfigSynced) {
        state.bootConfigSynced = true;
        els.selScreenSec.value = String(s.screen_seconds);
        els.chkAod.checked = s.aod;
        els.chkNotifyWake.checked = s.notify_wake;
      }

      if (s.vibration_seq > state.vibrationSeq) {
        if (state.vibrationSeq > 0) triggerVibration();
        state.vibrationSeq = s.vibration_seq;
      }

      if (s.frame_id > 0) {
        els.overlay.hidden = true;
        if (s.frame_id !== state.frameId) {
          state.frameId = s.frame_id;
          const img = new Image();
          img.onload = () => ctx.drawImage(img, 0, 0);
          img.src = `/api/frame.png?id=${s.frame_id}`;
        }
      } else {
        els.overlay.hidden = false;
        els.overlayText.textContent = s.status || '等待畫面輸出…';
      }

      if (s.logs !== null) {
        state.logRev = s.log_rev;
        state.logs = s.logs;
        renderLogs();
      }
    } catch (_) {
      els.statusDot.className = 'dot fault';
      els.statusText.textContent = '連線中斷';
    }
    setTimeout(poll, 250);
  }

  poll();
})();
