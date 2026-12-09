const PRESETS = {
  topo: {
    mode: 'topo',
    occupation_s: 30,
    max_occupation_s: 120,
    minRtkFixedS: 5,
    maxPDOP: 2.5,
    maxDiffAge: 5,
    maxTilt: 5,
    maxHAcc: 0.02,
    maxVAcc: 0.03,
    maxHorizStd: 0.015,
    maxVertStd: 0.025,
    minSV: 12,
    hint: 'Topo: detail points — single occupation.',
  },
  control: {
    mode: 'control',
    occupation_s: 90,
    max_occupation_s: 180,
    minRtkFixedS: 10,
    maxPDOP: 2.0,
    maxDiffAge: 5,
    maxTilt: 5,
    maxHAcc: 0.01,
    maxVAcc: 0.02,
    maxHorizStd: 0.01,
    maxVertStd: 0.02,
    minSV: 12,
    hint: 'Control: 1 cm class — double occupation with re-init required.',
  },
};

const QC_LIMITS = {
  minSV: 12,
  maxPDOP: 2.0,
  maxDiffAge: 5,
  maxTilt: 5,
  maxHAcc: 0.01,
  maxVAcc: 0.02,
  maxHorizStd: 0.01,
  maxVertStd: 0.02,
  minRtkFixedS: 10,
  minQcSamples: 10,
};

let currentMode = 'control';

function applyPresetToUi(mode) {
  const p = PRESETS[mode] || PRESETS.control;
  currentMode = p.mode;
  Object.assign(QC_LIMITS, {
    minSV: p.minSV,
    maxPDOP: p.maxPDOP,
    maxDiffAge: p.maxDiffAge,
    maxTilt: p.maxTilt,
    maxHAcc: p.maxHAcc,
    maxVAcc: p.maxVAcc,
    maxHorizStd: p.maxHorizStd,
    maxVertStd: p.maxVertStd,
    minRtkFixedS: p.minRtkFixedS,
  });
  document.getElementById('occupation-s').value = p.occupation_s;
  document.getElementById('occupation-s').max = mode === 'control' ? 180 : 120;
  document.getElementById('occupation-label').textContent = `${p.occupation_s} s`;
  document.getElementById('sigma-h-mm').value = Math.round(p.maxHorizStd * 1000);
  document.getElementById('sigma-v-mm').value = Math.round(p.maxVertStd * 1000);
  document.getElementById('max-wait-s').value = p.max_occupation_s;
  document.getElementById('mode-topo').classList.toggle('active', mode === 'topo');
  document.getElementById('mode-control').classList.toggle('active', mode === 'control');
  document.getElementById('mode-hint').textContent = p.hint;
  syncGateLabels();
}

function syncGateLabels() {
  const set = (gate, text) => {
    const el = document.querySelector(`[data-gate="${gate}"] .qc-label`);
    if (el) {
      el.textContent = text;
      el.removeAttribute('data-base');
    }
  };
  set('pdop', `pDOP ≤ ${QC_LIMITS.maxPDOP}`);
  set('diff', `Diff age ≤ ${QC_LIMITS.maxDiffAge} s`);
  set('hacc', `hAcc ≤ ${(QC_LIMITS.maxHAcc * 1000).toFixed(0)} mm`);
  set('vacc', `vAcc ≤ ${(QC_LIMITS.maxVAcc * 1000).toFixed(0)} mm`);
  set('horiz', `Tip horiz σ ≤ ${(QC_LIMITS.maxHorizStd * 1000).toFixed(0)} mm`);
  set('vert', `Tip vert σ ≤ ${(QC_LIMITS.maxVertStd * 1000).toFixed(0)} mm`);
}

function syncSigmaLimitsFromInputs() {
  const hMm = parseFloat(document.getElementById('sigma-h-mm').value);
  const vMm = parseFloat(document.getElementById('sigma-v-mm').value);
  if (hMm > 0) QC_LIMITS.maxHorizStd = hMm / 1000;
  if (vMm > 0) QC_LIMITS.maxVertStd = vMm / 1000;
  syncGateLabels();
}

function sendModeConfig() {
  syncSigmaLimitsFromInputs();
  const occupation_s = parseInt(document.getElementById('occupation-s').value, 10);
  const max_occupation_s = parseInt(document.getElementById('max-wait-s').value, 10);
  const hi_m = parseFloat(document.getElementById('hi-m').value) || 1.55;
  DgpsWs.send({
    cmd: 'set_config',
    mode: currentMode,
    occupation_s,
    max_occupation_s,
    hi_m,
    min_rtk_fixed_s: QC_LIMITS.minRtkFixedS,
    qc: {
      max_p_dop: QC_LIMITS.maxPDOP,
      max_diff_age_s: QC_LIMITS.maxDiffAge,
      max_tilt_deg: QC_LIMITS.maxTilt,
      max_h_acc_m: QC_LIMITS.maxHAcc,
      max_v_acc_m: QC_LIMITS.maxVAcc,
      max_horiz_std_m: QC_LIMITS.maxHorizStd,
      max_vert_std_m: QC_LIMITS.maxVertStd,
      min_num_sv: QC_LIMITS.minSV,
    },
  });
}

let lastTelemetry = null;
let renderedPointCount = 0;
let pointsRefreshPending = false;
let pointsRefreshTimer = null;

function fmt(v, digits = 4) {
  return typeof v === 'number' && !Number.isNaN(v) ? v.toFixed(digits) : '—';
}

function fmtMm(m) {
  return typeof m === 'number' && !Number.isNaN(m) ? `${(m * 1000).toFixed(1)} mm` : '—';
}

/** Geoid separation N = h − H (ellipsoidal − MSL). */
function geoidSepM(hEll, hMsl) {
  if (typeof hEll !== 'number' || typeof hMsl !== 'number') return null;
  return hEll - hMsl;
}

function fmtCm(m) {
  return typeof m === 'number' && !Number.isNaN(m) ? `${(m * 100).toFixed(1)} cm` : '—';
}

function fmtHz(v) {
  return typeof v === 'number' && !Number.isNaN(v) ? `${v.toFixed(v >= 10 ? 1 : 2)} Hz` : '—';
}

function requestPointsList() {
  if (pointsRefreshPending) return;
  pointsRefreshPending = true;
  /* Self-heal: if the points_list reply never arrives (dropped frame, race),
   * clear the pending flag so telemetry-driven retries can go through. */
  clearTimeout(pointsRefreshTimer);
  pointsRefreshTimer = setTimeout(() => {
    pointsRefreshPending = false;
  }, 1500);
  DgpsWs.send({ cmd: 'get_points' });
}

function horizDistanceM(aLat, aLon, bLat, bLon) {
  if ([aLat, aLon, bLat, bLon].some((v) => typeof v !== 'number' || Number.isNaN(v))) {
    return null;
  }
  /* WGS-84 metres-per-degree at the mean latitude (series expansion). */
  const meanLatRad = ((aLat + bLat) * Math.PI) / 360.0;
  const mPerDegLat = 111132.95 - 559.85 * Math.cos(2 * meanLatRad) + 1.175 * Math.cos(4 * meanLatRad);
  const mPerDegLon = 111412.88 * Math.cos(meanLatRad) - 93.5 * Math.cos(3 * meanLatRad);
  const dLatM = (bLat - aLat) * mPerDegLat;
  const dLonM = (bLon - aLon) * mPerDegLon;
  return Math.sqrt(dLatM * dLatM + dLonM * dLonM);
}

function setFixBadge(carrSoln) {
  const el = document.getElementById('fix-badge');
  if (carrSoln === 2) {
    el.textContent = 'RTK Fixed';
    el.className = 'fix fixed';
  } else if (carrSoln === 1) {
    el.textContent = 'RTK Float';
    el.className = 'fix float';
  } else {
    el.textContent = 'No RTK Fix';
    el.className = 'fix none';
  }
}

function showUprightToast(text, kind = '') {
  const toast = document.getElementById('upright-toast');
  if (!toast) return;
  toast.textContent = text;
  toast.className = `toast ${kind}`.trim();
  toast.classList.remove('hidden');
}

function updateCalMeter(id, value) {
  const el = document.getElementById(id);
  if (!el) return;
  const v = typeof value === 'number' ? Math.max(0, Math.min(3, value)) : 0;
  el.textContent = `${v}/3`;
  const meter = el.closest('.cal-meter');
  const fill = meter?.querySelector('.cal-fill');
  if (fill) {
    fill.style.width = `${(v / 3) * 100}%`;
  }
}

function updateCalUi(cal, surveyState) {
  const c = cal || {};
  updateCalMeter('cal-sys', c.sys);
  updateCalMeter('cal-gyro', c.gyro);
  updateCalMeter('cal-accel', c.accel);
  updateCalMeter('cal-mag', c.mag);

  const warn = document.getElementById('mag-cal-warn');
  if (warn) {
    warn.classList.toggle('hidden', c.mag_cal_ok !== false);
  }

  const badge = document.getElementById('upright-badge');
  if (badge) {
    if (c.upright_ref_set) {
      badge.textContent = 'Upright ref: saved';
      badge.className = 'badge connected';
    } else {
      badge.textContent = 'Upright ref: not set';
      badge.className = 'badge disconnected';
    }
  }

  const btnUpright = document.getElementById('btn-set-upright');
  if (btnUpright) {
    const capturing = surveyState === 'occupying' || surveyState === 'qc';
    btnUpright.disabled = capturing;
  }
}

function showToast(text, kind = '') {
  const toast = document.getElementById('capture-toast');
  toast.textContent = text;
  toast.className = `toast ${kind}`.trim();
  toast.classList.remove('hidden');
}

function updateTiltBubble(dotId, roll, pitch, tilt) {
  const dot = document.getElementById(dotId);
  if (!dot) return;

  const cx = parseFloat(dot.getAttribute('data-cx') || dot.parentElement.viewBox.baseVal.width / 2);
  const cy = parseFloat(dot.getAttribute('data-cy') || dot.parentElement.viewBox.baseVal.height / 2);
  if (!dot.hasAttribute('data-cx')) {
    dot.setAttribute('data-cx', cx);
    dot.setAttribute('data-cy', cy);
  }

  const maxRadius = dotId.includes('position') ? 48 : 36;
  const scale = maxRadius / QC_LIMITS.maxTilt;
  const dx = (typeof roll === 'number' ? roll : 0) * scale;
  const dy = (typeof pitch === 'number' ? pitch : 0) * scale;
  const dist = Math.sqrt(dx * dx + dy * dy);
  const clamped = dist > maxRadius ? maxRadius / dist : 1;
  const x = cx + dx * clamped;
  const y = cy + dy * clamped;

  dot.setAttribute('cx', x.toFixed(2));
  dot.setAttribute('cy', y.toFixed(2));

  const overLimit = typeof tilt === 'number' && tilt > QC_LIMITS.maxTilt;
  dot.classList.toggle('over-limit', overLimit);
  dot.classList.toggle('ok', !overLimit && typeof tilt === 'number');
}

function setQcItem(gate, pass, detail) {
  const li = document.querySelector(`#qc-checklist li[data-gate="${gate}"]`);
  if (!li) return;
  const label = li.querySelector('.qc-label');
  const base = label?.getAttribute('data-base') || label?.textContent || '';
  if (label && !label.getAttribute('data-base')) {
    label.setAttribute('data-base', base);
  }
  li.classList.remove('pass', 'fail', 'pending');
  if (pass === null) {
    li.classList.add('pending');
    li.querySelector('.qc-icon').textContent = '○';
    if (label) label.textContent = base;
  } else if (pass) {
    li.classList.add('pass');
    li.querySelector('.qc-icon').textContent = '✓';
    if (label) label.textContent = detail ? `${base} — ${detail}` : base;
  } else {
    li.classList.add('fail');
    li.querySelector('.qc-icon').textContent = '✕';
    if (label) label.textContent = detail ? `${base} — ${detail}` : base;
  }
}

function updateQcChecklist(g, i, s) {
  const occupying = s.state === 'occupying' || s.state === 'qc';
  const horizStd = occupying ? s.capture_horiz_std_m : null;
  const vertStd = occupying ? s.capture_vert_std_m : null;
  const phase = s.phase || 'idle';
  const phaseOk = phase !== 'await_reinit';

  setQcItem('rtk', g.carrSoln === 2, g.carrSoln === 2 ? 'fixed' : (g.carrSoln === 1 ? 'float' : 'none'));
  setQcItem('sats', g.numSV >= QC_LIMITS.minSV, `${g.numSV ?? '—'} SV`);
  setQcItem('pdop', typeof g.pDOP === 'number' && g.pDOP <= QC_LIMITS.maxPDOP, fmt(g.pDOP, 2));
  setQcItem('diff', typeof g.diffAge_s === 'number' && g.diffAge_s <= QC_LIMITS.maxDiffAge, `${fmt(g.diffAge_s, 1)} s`);
  setQcItem('tilt', i.valid && i.tilt_deg <= QC_LIMITS.maxTilt, `${fmt(i.tilt_deg, 1)}°`);
  setQcItem(
    'hacc',
    typeof g.hAcc_m === 'number' && g.hAcc_m > 0 ? g.hAcc_m <= QC_LIMITS.maxHAcc : null,
    g.hAcc_m > 0 ? fmtMm(g.hAcc_m) : 'waiting'
  );
  setQcItem(
    'vacc',
    typeof g.vAcc_m === 'number' && g.vAcc_m > 0 ? g.vAcc_m <= QC_LIMITS.maxVAcc : null,
    g.vAcc_m > 0 ? fmtMm(g.vAcc_m) : 'waiting'
  );
  setQcItem(
    'horiz',
    occupying && typeof horizStd === 'number' ? horizStd <= QC_LIMITS.maxHorizStd : null,
    occupying ? fmtMm(horizStd) : 'during capture'
  );
  setQcItem(
    'vert',
    occupying && typeof vertStd === 'number' ? vertStd <= QC_LIMITS.maxVertStd : null,
    occupying ? fmtMm(vertStd) : 'during capture'
  );
  setQcItem('hp', currentMode !== 'control' ? true : g.hp_active === true, g.hp_active ? 'HPPOSLLH' : 'PVT');
  setQcItem('phase', phaseOk, phase);
}

function updateCaptureUi(s, g) {
  const occupying = s.state === 'occupying' || s.state === 'qc';
  const progressWrap = document.getElementById('capture-progress-wrap');
  const btnCapture = document.getElementById('btn-capture');
  const btnCancel = document.getElementById('btn-cancel');
  const hint = document.getElementById('capture-hint');
  const minRtkS = s.min_rtk_fixed_s ?? QC_LIMITS.minRtkFixedS;
  const rtkAgeS = s.rtk_ready_age_s ?? 0;
  const captureReady = s.capture_ready === true;
  const phase = s.phase || 'idle';

  if (s.mode === 'topo' || s.mode === 'control') {
    if (s.mode !== currentMode) {
      applyPresetToUi(s.mode);
    }
  }

  progressWrap.classList.toggle('hidden', !occupying && phase === 'idle');
  btnCancel.disabled = !occupying;
  btnCapture.disabled = occupying || !captureReady;

  const phaseEl = document.getElementById('capture-phase');
  if (phaseEl) phaseEl.textContent = phase;

  if (phase === 'await_reinit') {
    hint.textContent = `Occupation 1 stored for ${s.pending_point_id || 'point'}. Cover antenna to lose Fixed, then uncover and wait for re-fix before occupation 2.`;
    hint.className = 'hint warn';
    progressWrap.classList.remove('hidden');
    document.getElementById('capture-state-label').textContent = 'Re-init required';
    document.getElementById('capture-progress-pct').textContent = 'wait';
  } else if (occupying) {
    const pct = s.occupation_pct ?? 0;
    const converging = s.capture_converging === true;
    let stateLabel = phase === 'occ2' ? 'Occupation 2' : (phase === 'occ1' ? 'Occupation 1' : 'Occupying');
    if (s.state === 'qc') {
      stateLabel = 'Final QC';
    } else if (converging) {
      const sigmaMm = (s.capture_horiz_std_m ?? 0) * 1000;
      stateLabel = `Converging: σ ${sigmaMm.toFixed(1)} mm → ${(QC_LIMITS.maxHorizStd * 1000).toFixed(0)} mm`;
    }
    document.getElementById('capture-state-label').textContent = stateLabel;
    document.getElementById('capture-progress-pct').textContent = converging ? 'waiting' : `${pct}%`;
    document.getElementById('capture-progress-fill').style.width = `${pct}%`;
    document.querySelector('.progress-bar').setAttribute('aria-valuenow', pct);
    document.getElementById('capture-samples').textContent = s.capture_samples ?? 0;
    const restarts = s.capture_restarts ?? 0;
    document.getElementById('capture-bad-samples').textContent =
      restarts > 0 ? `${s.capture_bad_samples ?? 0} (${restarts} restart${restarts > 1 ? 's' : ''})` : (s.capture_bad_samples ?? 0);
    document.getElementById('capture-horiz-std').textContent = fmtMm(s.capture_horiz_std_m);
    document.getElementById('capture-vert-std').textContent = fmtMm(s.capture_vert_std_m);
    hint.textContent = s.capture_live_ok
      ? 'QC-passing tip samples within survey limits.'
      : ((s.capture_restarts ?? 0) > 0
        ? 'Tip moved — hold still; statistics restarted and rebuilding.'
        : 'Hold steady — waiting for QC-passing samples.');
    hint.className = s.capture_live_ok ? 'hint ok' : 'hint warn';
  } else if (g.carrSoln !== 2) {
    hint.textContent = 'Requires RTK fixed fix before starting capture.';
    hint.className = 'hint';
  } else if (!captureReady) {
    const remain = Math.max(0, minRtkS - rtkAgeS);
    hint.textContent = `RTK fixed — hold steady ${fmt(remain, 1)} s more (${fmt(rtkAgeS, 1)} / ${minRtkS} s).`;
    hint.className = 'hint warn';
  } else if (phase === 'occ2') {
    hint.textContent = `Ready for occupation 2 of ${s.pending_point_id || 'point'}. Keep same Point ID.`;
    hint.className = 'hint ok';
  } else {
    hint.textContent = 'Ready to capture. Keep pole vertical and stable.';
    hint.className = 'hint ok';
  }
}

function updateImuUi(i) {
  const tiltText = i.tilt_deg != null ? `${fmt(i.tilt_deg, 1)}°` : '—';
  const rollText = i.roll != null ? `${fmt(i.roll, 1)}°` : '—';
  const pitchText = i.pitch != null ? `${fmt(i.pitch, 1)}°` : '—';
  const yawText = i.yaw != null ? `${fmt(i.yaw, 1)}°` : '—';

  ['imu-roll', 'imu-roll-status'].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.textContent = rollText;
  });
  ['imu-pitch', 'imu-pitch-status'].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.textContent = pitchText;
  });
  ['imu-yaw', 'imu-yaw-status'].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.textContent = yawText;
  });

  const tiltBig = document.getElementById('imu-tilt-big');
  if (tiltBig) {
    tiltBig.textContent = tiltText;
    tiltBig.classList.toggle('over-limit', i.tilt_deg > QC_LIMITS.maxTilt);
    tiltBig.classList.toggle('ok', i.valid && i.tilt_deg <= QC_LIMITS.maxTilt);
  }
  const tiltStatus = document.getElementById('imu-tilt-status');
  if (tiltStatus) tiltStatus.textContent = tiltText;

  const quatEl = document.getElementById('imu-quat');
  if (quatEl && i.quat_w != null) {
    quatEl.textContent = `${fmt(i.quat_w, 3)}, ${fmt(i.quat_x, 3)}, ${fmt(i.quat_y, 3)}, ${fmt(i.quat_z, 3)}`;
  }

  const hint = document.getElementById('tilt-hint');
  if (hint) {
    if (!i.valid) {
      hint.textContent = 'IMU not ready';
      hint.className = 'tilt-hint';
    } else if (i.tilt_deg > QC_LIMITS.maxTilt) {
      hint.textContent = `Tilt ${fmt(i.tilt_deg, 1)}° exceeds ${QC_LIMITS.maxTilt}° limit`;
      hint.className = 'tilt-hint warn';
    } else {
      hint.textContent = 'Pole vertical — within capture tilt limit';
      hint.className = 'tilt-hint ok';
    }
  }

  updateTiltBubble('bubble-dot-position', i.roll, i.pitch, i.tilt_deg);
  updateTiltBubble('bubble-dot-status', i.roll, i.pitch, i.tilt_deg);
}

function renderUbxRates(msgs) {
  const wrap = document.getElementById('ubx-msg-list');
  if (!wrap) return;
  const list = Array.isArray(msgs) ? msgs : [];
  if (!list.length) {
    wrap.innerHTML = '<div class="ubx-msg-empty">Waiting for UBX frames...</div>';
    return;
  }

  wrap.innerHTML = list.map((m) => `
    <div class="ubx-msg-row">
      <div class="ubx-msg-name">${m.name || `0x${Number(m.cls || 0).toString(16)}-0x${Number(m.id || 0).toString(16)}`}</div>
      <div class="ubx-msg-meta">cls 0x${Number(m.cls || 0).toString(16).padStart(2, '0').toUpperCase()} / id 0x${Number(m.id || 0).toString(16).padStart(2, '0').toUpperCase()}</div>
      <div class="ubx-msg-rate">${fmtHz(m.freq_hz)}</div>
      <div class="ubx-msg-count">${m.count ?? 0} frames</div>
    </div>
  `).join('');
}

function renderTelemetry(msg) {
  lastTelemetry = msg;
  const g = msg.gnss || {};
  const n = msg.ntrip || {};
  const i = msg.imu || {};
  const s = msg.survey || {};
  const c = msg.compensated || {};

  setFixBadge(g.carrSoln);
  document.getElementById('num-sv').textContent = g.numSV ?? '—';
  document.getElementById('pdop').textContent = fmt(g.pDOP, 2);
  document.getElementById('h-acc').textContent = fmtMm(g.hAcc_m);
  document.getElementById('v-acc').textContent = fmtMm(g.vAcc_m);
  document.getElementById('acc-source').textContent = g.hp_active ? 'HPPOSLLH' : 'PVT';
  document.getElementById('diff-age').textContent = g.diffAge_s != null ? `${fmt(g.diffAge_s, 1)} s` : '—';
  document.getElementById('fix-type').textContent = g.fixType ?? '—';
  renderUbxRates(g.ubx_msgs);

  document.getElementById('ntrip-connected').textContent = n.connected ? 'Yes' : 'No';
  document.getElementById('ntrip-mount').textContent = n.mountpoint || '—';
  document.getElementById('ntrip-bytes').textContent = n.bytes_rx ?? '—';
  document.getElementById('ntrip-gga-age').textContent = n.last_gga_age_s != null ? `${fmt(n.last_gga_age_s, 1)} s` : '—';

  document.getElementById('survey-state').textContent = s.state || '—';
  document.getElementById('occupation-pct').textContent = s.occupation_pct != null ? `${s.occupation_pct}%` : '—';
  document.getElementById('last-qc').textContent = s.last_qc || '—';
  document.getElementById('session-count').textContent = s.session_points ?? '—';
  if (typeof s.session_points === 'number' && s.session_points !== renderedPointCount) {
    requestPointsList();
  }

  const antGeoid = (typeof g.geoid_sep === 'number') ? g.geoid_sep : geoidSepM(g.h_ell, g.h_msl);
  const tipGeoid = (typeof c.geoid_sep === 'number') ? c.geoid_sep : geoidSepM(c.h_ell, c.h_msl);

  document.getElementById('ant-lat').textContent = fmt(g.lat, 8);
  document.getElementById('ant-lon').textContent = fmt(g.lon, 8);
  document.getElementById('ant-h-ell').textContent = fmt(g.h_ell, 3);
  document.getElementById('ant-geoid').textContent = fmt(antGeoid, 3);
  document.getElementById('ant-h-msl').textContent = fmt(g.h_msl, 3);

  document.getElementById('comp-lat').textContent = fmt(c.lat, 8);
  document.getElementById('comp-lon').textContent = fmt(c.lon, 8);
  document.getElementById('comp-h-ell').textContent = fmt(c.h_ell, 3);
  document.getElementById('comp-geoid').textContent = fmt(tipGeoid, 3);
  document.getElementById('comp-h-msl').textContent = fmt(c.h_msl, 3);

  const geoidWarn = document.getElementById('geoid-warn');
  if (geoidWarn) {
    const weak = !!g.geoid_weak && !g.geoid_manual;
    geoidWarn.classList.toggle('hidden', !weak);
  }
  const geoidSource = document.getElementById('geoid-source');
  if (geoidSource) {
    geoidSource.textContent = g.geoid_source || (g.geoid_manual ? 'manual' : 'gnss');
  }
  const geoidNGnss = document.getElementById('geoid-n-gnss');
  if (geoidNGnss) {
    geoidNGnss.textContent = fmt(g.geoid_sep_gnss, 3);
  }
  const geoidNApplied = document.getElementById('geoid-n-applied');
  if (geoidNApplied) {
    geoidNApplied.textContent = fmt(g.geoid_sep, 3);
  }
  const geoidManual = document.getElementById('geoid-manual');
  if (geoidManual && document.activeElement !== geoidManual) {
    geoidManual.checked = !!g.geoid_manual;
  }
  const geoidNM = document.getElementById('geoid-n-m');
  if (geoidNM && document.activeElement !== geoidNM && typeof g.geoid_sep === 'number' && g.geoid_manual) {
    geoidNM.value = g.geoid_sep.toFixed(3);
  }

  const compHorizM = horizDistanceM(g.lat, g.lon, c.lat, c.lon);
  const compVertM = (typeof g.h_msl === 'number' && typeof c.h_msl === 'number') ? Math.abs(g.h_msl - c.h_msl) : null;
  const comp3dM = (typeof compHorizM === 'number' && typeof compVertM === 'number')
    ? Math.sqrt(compHorizM * compHorizM + compVertM * compVertM)
    : null;
  document.getElementById('comp-offset-h').textContent = fmtCm(compHorizM);
  document.getElementById('comp-offset-v').textContent = fmtCm(compVertM);
  document.getElementById('comp-offset-3d').textContent = fmtCm(comp3dM);

  updateImuUi(i);
  updateCalUi(i.cal, s.state);
  updateQcChecklist(g, i, s);
  updateCaptureUi(s, g);

  if (typeof g.lat === 'number' && typeof g.lon === 'number') {
    const link = document.getElementById('map-link');
    link.href = `https://www.openstreetmap.org/?mlat=${g.lat}&mlon=${g.lon}#map=19/${g.lat}/${g.lon}`;
  }
}

function renderPoints(data) {
  const tbody = document.querySelector('#points-table tbody');
  tbody.innerHTML = '';
  const points = (data && data.points) || [];
  renderedPointCount = points.length;
  pointsRefreshPending = false;
  clearTimeout(pointsRefreshTimer);
  let prevPoint = null;
  points.forEach((p) => {
    const tr = document.createElement('tr');
    const prevDistM = prevPoint
      ? horizDistanceM(prevPoint.comp_lat, prevPoint.comp_lon, p.comp_lat, p.comp_lon)
      : null;
    const prevDistCm = typeof prevDistM === 'number' ? `${(prevDistM * 100).toFixed(1)} cm` : '—';
    const pair = typeof p.pair_delta_m === 'number' && p.pair_delta_m > 0 ? fmtMm(p.pair_delta_m) : '—';
    const lat = typeof p.comp_lat === 'number' ? p.comp_lat : p.lat;
    const lon = typeof p.comp_lon === 'number' ? p.comp_lon : p.lon;
    const hEll = typeof p.comp_h_ell === 'number' ? p.comp_h_ell : p.h_ell;
    const hMsl = typeof p.comp_h === 'number' ? p.comp_h : p.h_msl;
    const nGeoid = geoidSepM(hEll, hMsl);
    tr.innerHTML = `<td>${p.point_id}</td><td>${p.mode || '—'}</td><td>${p.occupation_index || '—'}</td><td>${fmt(lat, 8)}</td><td>${fmt(lon, 8)}</td><td>${fmt(hEll, 3)}</td><td>${fmt(nGeoid, 3)}</td><td>${fmt(hMsl, 3)}</td><td>${fmtMm(p.horiz_std_m)}</td><td>${fmtMm(p.vert_std_m)}</td><td>${pair}</td><td>${prevDistCm}</td>`;
    tbody.appendChild(tr);
    prevPoint = p;
  });
}

document.querySelectorAll('.tab').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach((b) => b.classList.remove('active'));
    document.querySelectorAll('.panel').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    document.getElementById(`tab-${btn.dataset.tab}`).classList.add('active');
    if (btn.dataset.tab === 'session') {
      requestPointsList();
    }
  });
});

document.getElementById('occupation-s').addEventListener('input', (e) => {
  document.getElementById('occupation-label').textContent = `${e.target.value} s`;
});

['sigma-h-mm', 'sigma-v-mm'].forEach((id) => {
  document.getElementById(id).addEventListener('change', syncSigmaLimitsFromInputs);
});
syncSigmaLimitsFromInputs();

document.getElementById('mode-topo').addEventListener('click', () => {
  applyPresetToUi('topo');
  sendModeConfig();
  showToast('Topo mode applied', 'success');
});

document.getElementById('mode-control').addEventListener('click', () => {
  applyPresetToUi('control');
  sendModeConfig();
  showToast('Control mode applied', 'success');
});

document.getElementById('btn-capture').addEventListener('click', () => {
  const survey = lastTelemetry?.survey || {};
  if (survey.phase === 'await_reinit') {
    showToast('Re-init required — lose Fixed then re-fix before occupation 2', 'error');
    return;
  }
  if (!survey.capture_ready) {
    const minRtkS = survey.min_rtk_fixed_s ?? QC_LIMITS.minRtkFixedS;
    const rtkAgeS = survey.rtk_ready_age_s ?? 0;
    if (lastTelemetry?.gnss?.carrSoln !== 2) {
      showToast('Cannot capture — RTK not fixed', 'error');
    } else {
      const remain = Math.max(0, minRtkS - rtkAgeS);
      showToast(`Hold RTK fixed ${fmt(remain, 1)} s more before capture`, 'error');
    }
    return;
  }
  const point_id = document.getElementById('point-id').value.trim() || 'P001';
  const hi_m = parseFloat(document.getElementById('hi-m').value) || 1.55;
  sendModeConfig();
  DgpsWs.send({ cmd: 'capture', point_id, hi_m });
  const phaseHint = survey.phase === 'occ2' ? ' (occupation 2)' : (currentMode === 'control' ? ' (occupation 1)' : '');
  showToast(`Capturing ${point_id}${phaseHint}...`, '');
});

document.getElementById('btn-cancel').addEventListener('click', () => {
  DgpsWs.send({ cmd: 'cancel_capture' });
  showToast('Capture cancelled', '');
});

document.getElementById('btn-refresh-points').addEventListener('click', () => {
  requestPointsList();
});

document.getElementById('btn-export').addEventListener('click', () => {
  DgpsWs.send({ cmd: 'export_session' });
  showToast('Export requested', 'success');
});

document.getElementById('btn-save-settings').addEventListener('click', () => {
  const url = document.getElementById('ws-url').value.trim();
  if (url) {
    DgpsConfig.setWsUrl(url);
    DgpsWs.connect();
  }
});

document.getElementById('btn-set-upright').addEventListener('click', () => {
  if (!window.confirm('Set current pole orientation as upright (zero tilt)?\n\nHold the pole perfectly vertical before confirming.')) {
    return;
  }
  showUprightToast('Setting upright reference...', '');
  DgpsWs.send({ cmd: 'set_imu_upright_ref' });
});

DgpsWs.on('status', ({ connected, message }) => {
  const el = document.getElementById('conn-status');
  el.textContent = message;
  el.className = `badge ${connected ? 'connected' : 'disconnected'}`;
  if (connected) {
    renderedPointCount = 0;
    pointsRefreshPending = false;
    requestPointsList();
  } else {
    pointsRefreshPending = false;
  }
});

document.getElementById('btn-geoid-apply').addEventListener('click', () => {
  const n_m = parseFloat(document.getElementById('geoid-n-m').value);
  if (Number.isNaN(n_m)) {
    showToast('Enter a valid manual N (m)', 'error');
    return;
  }
  document.getElementById('geoid-manual').checked = true;
  DgpsWs.send({ cmd: 'set_geoid', manual: true, n_m });
});

document.getElementById('btn-geoid-gnss').addEventListener('click', () => {
  document.getElementById('geoid-manual').checked = false;
  DgpsWs.send({ cmd: 'set_geoid', manual: false });
});

document.getElementById('btn-geoid-calibrate').addEventListener('click', () => {
  const known = parseFloat(document.getElementById('geoid-known-h').value);
  if (Number.isNaN(known)) {
    showToast('Enter known H MSL from the other DGPS (m)', 'error');
    return;
  }
  const tipHEll = lastTelemetry?.compensated?.h_ell ?? lastTelemetry?.gnss?.h_ell;
  if (typeof tipHEll === 'number') {
    document.getElementById('geoid-n-m').value = (tipHEll - known).toFixed(3);
  }
  DgpsWs.send({ cmd: 'calibrate_geoid', known_h_msl_m: known });
});

DgpsWs.on('telemetry', renderTelemetry);
DgpsWs.on('points_list', (msg) => renderPoints(msg.data || msg));
DgpsWs.on('point_recorded', (msg) => {
  const d = msg.data || {};
  const std = d.horiz_std_m != null ? ` (σ ${fmtMm(d.horiz_std_m)} / ${fmtMm(d.vert_std_m)})` : '';
  const pair = d.pair_delta_m != null ? ` — pair Δ ${fmtMm(d.pair_delta_m)}` : '';
  const check = d.check_delta_m != null ? ` — prev dist ${fmtMm(d.check_delta_m)}` : '';
  showToast(`Recorded ${d.point_id || 'point'}${std}${pair}${check}`, 'success');
  requestPointsList();
});
DgpsWs.on('geoid_updated', (msg) => {
  const d = msg.data || {};
  if (d.ok) {
    const n = typeof d.n_m === 'number' ? ` N=${d.n_m.toFixed(3)} m` : '';
    const H = typeof d.H === 'number' ? ` → H=${d.H.toFixed(3)} m` : '';
    showToast(`Geoid ${d.source || (d.manual ? 'manual' : 'gnss')}${n}${H}`, 'success');
  } else {
    showToast(`Geoid update failed${d.reason ? `: ${d.reason}` : ''}`, 'error');
  }
});
DgpsWs.on('occupation1_stored', (msg) => {
  const d = msg.data || {};
  showToast(`Occupation 1 stored for ${d.point_id || 'point'} — re-init required`, '');
});
DgpsWs.on('reinit_required', () => {
  showToast('Cover antenna to lose Fixed, then uncover for re-fix', '');
});
DgpsWs.on('reinit_complete', (msg) => {
  const d = msg.data || {};
  showToast(`Re-init complete — capture occupation 2 of ${d.point_id || 'point'}`, 'success');
});
DgpsWs.on('capture_rejected', (msg) => {
  const reason = msg.data?.reason || 'QC failed';
  showToast(`Rejected: ${reason}`, 'error');
});
DgpsWs.on('export_done', () => showToast('Session exported to SD card', 'success'));
DgpsWs.on('imu_upright_set', (msg) => {
  const d = msg.data || {};
  if (d.ok) {
    showUprightToast(d.persisted ? 'Upright reference saved (persists across reboot)' : 'Upright reference saved', 'success');
  } else {
    showUprightToast(`Failed: ${d.reason || 'unknown error'}`, 'error');
  }
});

applyPresetToUi('control');
document.getElementById('ws-url').value = DgpsConfig.getWsUrl();
DgpsWs.connect();
