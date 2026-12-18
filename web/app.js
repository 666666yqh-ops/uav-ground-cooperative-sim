(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const FONT = '"Segoe UI","Microsoft YaHei","PingFang SC",sans-serif';

  const state = {
    meta: null, snap: null, lastT: -1,
    trailDrone: [], trailPayload: [], inflight: false,
    logKey: '', speedSynced: null,
  };

  // ------------------------------------------------------------------ 通信
  async function getJSON(url, opts) {
    const r = await fetch(url, opts);
    if (!r.ok) throw new Error('HTTP ' + r.status);
    return r.json();
  }
  async function ctl(body) {
    await getJSON('/api/control', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    });
  }
  async function loadMeta() {
    const m = await getJSON('/api/meta');
    state.meta = m;
    const taskDef = m.tasks.find(t => t.id === m.task) || m.tasks[0];
    $('chipTask').textContent = taskDef.name;
    $('chipPerception').textContent = '感知: ' + m.perception;
    $('chipController').textContent = '控制器: ' + m.controller;
    $('selTask').value = m.task;
    state.trailDrone = []; state.trailPayload = [];
    state.lastT = -1; state.logKey = '';
    if (state.snap) render(state.snap);
  }

  // ------------------------------------------------------------------ 按钮
  $('btnStart').addEventListener('click', () => ctl({ action: 'start' }));
  $('btnReset').addEventListener('click', async () => {
    await ctl({ action: 'reset', task: $('selTask').value });
    await loadMeta();
  });
  $('btnPause').addEventListener('click', async () => {
    const s = state.snap; if (!s) return;
    await ctl({ action: s.paused ? 'resume' : 'pause' });
  });
  $('selTask').addEventListener('change', async (e) => {
    await ctl({ action: 'reset', task: e.target.value });
    await loadMeta();
  });
  $('speedSeg').addEventListener('click', async (e) => {
    const b = e.target.closest('button'); if (!b) return;
    await ctl({ action: 'speed', value: parseFloat(b.dataset.speed) });
  });
  window.addEventListener('resize', () => { if (state.snap) render(state.snap); });

  // ------------------------------------------------------------------ 轮询
  async function poll() {
    if (state.inflight) { setTimeout(poll, 40); return; }
    state.inflight = true;
    try {
      const s = await getJSON('/api/state');
      onSnap(s);
    } catch (e) { /* 后端暂不可用则忽略 */ }
    state.inflight = false;
    setTimeout(poll, 45);
  }

  function pushTrail(arr, x, y, minDist, maxLen) {
    if (arr.length) {
      const [lx, ly] = arr[arr.length - 1];
      if (Math.hypot(x - lx, y - ly) < minDist) return;
    }
    arr.push([x, y]);
    if (arr.length > maxLen) arr.shift();
  }

  function onSnap(s) {
    // 重开检测（t 回退）
    if (s.t + 1e-6 < state.lastT || (s.t === 0 && state.lastT > 0.5)) {
      state.trailDrone = []; state.trailPayload = [];
    }
    if (s.started && !s.finished) {
      if (s.drone.airborne) pushTrail(state.trailDrone, s.drone.x, s.drone.y, 6, 520);
      if (s.payload.state === 'falling') pushTrail(state.trailPayload, s.payload.x, s.payload.y, 5, 140);
    }
    state.lastT = s.t;
    state.snap = s;
    if (state.speedSynced !== s.speed) {
      state.speedSynced = s.speed;
      [...$('speedSeg').children].forEach(b => b.classList.toggle('on', parseFloat(b.dataset.speed) === s.speed));
    }
    render(s);
  }

  function render(s) {
    renderHeader(s);
    renderScore(s);
    renderTelemetry(s);
    renderLog(s);
    drawArena(s);
    drawSide(s);
  }

  // ------------------------------------------------------------------ 头部 / 状态
  function renderHeader(s) {
    const statusChip = $('chipState');
    let chipText = '待命', chipCls = 'status-chip';
    if (s.finished) {
      if (s.finishReason === 'complete') { chipText = '已完成'; chipCls += ' ok'; }
      else if (s.finishReason === 'crashed') { chipText = '任务失败'; chipCls += ' bad'; }
      else { chipText = '已超时结束'; chipCls += ' warn'; }
    } else if (s.paused) { chipText = '已暂停'; chipCls += ' warn'; }
    else if (s.started) { chipText = '运行中 ' + s.speed + '×'; chipCls += ' ok'; }
    statusChip.textContent = chipText;
    statusChip.className = chipCls;

    $('btnStart').disabled = s.started || s.finished;
    $('btnPause').disabled = !s.started || s.finished;
    $('btnPause').textContent = s.paused ? '继续' : '暂停';

    $('statusText').textContent = s.status + (s.paused && s.started && !s.finished ? '（已暂停）' : '');
    const dot = $('statusDot');
    dot.className = 'status-dot' + (s.finished
      ? (s.finishReason === 'complete' ? ' done' : ' bad')
      : (s.started && !s.paused ? ' live' : ''));
    $('timerVal').textContent = s.t.toFixed(2);

    const ms = buildMilestones(s);
    $('milestones').innerHTML = ms.map(m => `<span class="ms ${m.cls}">${m.label}</span>`).join('');
  }

  function fmtT(v) { return v == null ? '—' : v.toFixed(2) + 's'; }

  function buildMilestones(s) {
    const e = s.extra || {};
    const sc = state.meta.scoring;
    const items = [];
    const add = (label, val, done, active) => items.push({
      label: label + ' ' + val, cls: done ? 'done' : (active ? 'active' : ''),
    });
    if (s.task === 'throw') {
      add('到B', fmtT(e.t_B), e.t_B != null, false);
      add('到D', fmtT(e.t_D), e.t_D != null, false);
      add('悬停', (e.hover_acc || 0).toFixed(1) + '/' + (e.hover_need || 3) + 's',
        !!e.hover_done, !e.hover_done && s.started);
      add('抛投', fmtT(e.t_rel), e.t_rel != null, false);
      add('落点', e.payload_d != null ? e.payload_d.toFixed(1) + 'cm' : '—',
        e.payload_d != null && e.payload_d <= sc.hitRadius, false);
      add('降落H', fmtT(e.t_land_H), e.t_land_H != null, false);
      add('小车完成', fmtT(e.t_lap), e.t_lap != null, false);
    } else {
      add('到B', fmtT(e.t_B), e.t_B != null, false);
      add('到D', fmtT(e.t_D), e.t_D != null, false);
      add('平台降落', fmtT(e.t_land_car), e.t_land_car != null, false);
      add('平台停留', (e.stay_acc || 0).toFixed(1) + '/' + (e.stay_need || 5) + 's',
        !!e.stay_ok, s.drone.attached && !e.stay_ok);
      add('降落H', fmtT(e.t_land_H), e.t_land_H != null, false);
      add('小车完成', fmtT(e.t_lap), e.t_lap != null, false);
    }
    return items;
  }

  // ------------------------------------------------------------------ 评分
  function renderScore(s) {
    const sc = s.score;
    $('scoreTotal').textContent = sc.total.toFixed(1);
    $('scoreBarFill').style.width = (sc.max > 0 ? Math.min(100, sc.total / sc.max * 100) : 0) + '%';
    let html = '';
    for (const it of sc.items) {
      html += `<div class="score-item ${it.level}">
        <div class="tag">${it.id}</div>
        <div class="name">${it.name}</div>
        <div class="pts">${it.points.toFixed(1)} / ${it.max}</div>
        <div class="detail">${it.detail}</div>
      </div>`;
    }
    $('scoreItems').innerHTML = html;
    let notes = '';
    for (const p of sc.penalties) notes += `<div class="note bad">扣分：${p.name}　−${p.points}</div>`;
    for (const n of sc.notes) notes += `<div class="note">${n}</div>`;
    $('scoreNotes').innerHTML = notes;
  }

  // ------------------------------------------------------------------ 遥测
  function renderTelemetry(s) {
    const d = s.drone, c = s.car, p = s.payload;
    $('tDroneXY').textContent = `${d.x.toFixed(1)}, ${d.y.toFixed(1)} cm`;
    $('tDroneZ').textContent = `${d.z.toFixed(1)} cm`;
    $('tDroneV').textContent = `${d.vx.toFixed(0)}, ${d.vy.toFixed(0)}, ${d.vz.toFixed(0)}`;
    $('tDroneState').textContent = d.attached ? '停于小车平台' : (d.airborne ? '空中飞行' : '地面');
    $('tCarXY').textContent = `${c.x.toFixed(1)}, ${c.y.toFixed(1)} cm`;
    $('tCarV').textContent = `${c.v.toFixed(1)} cm/s`;
    $('tCarProg').textContent = c.lapDone ? '完成一圈' : `${c.progress.toFixed(1)}%`;
    $('tCarState').textContent = c.lapDone ? '已停在 A 点' : (c.v > 2 ? '循线行进中' : (s.started ? '停车/启动中' : '待命'));
    const pMap = { none: '无（任务二不携带物资）', carried: '随机携带', falling: '抛投下落中', rest_car: '已落在小车平台', rest_ground: '落在场地地面' };
    $('tPayState').textContent = pMap[p.state] || p.state;
    $('tPayD').textContent = p.d != null ? `${p.d.toFixed(1)} cm` : '—';
    $('tCam').textContent = s.camRadius > 0.5 ? `${s.camRadius.toFixed(1)} cm` : '—';
    $('tTask').textContent = s.task === 'throw' ? '抛投任务' : '动态起降';
    $('altNow').textContent = '高度 ' + s.drone.z.toFixed(1) + ' cm';
  }

  // ------------------------------------------------------------------ 日志
  function renderLog(s) {
    const evs = s.events || [];
    const last = evs.length ? evs[evs.length - 1] : null;
    const key = evs.length + '|' + (last ? last.t + '|' + last.text : '');
    if (key === state.logKey) return;
    state.logKey = key;
    let html = '';
    for (let i = evs.length - 1; i >= 0; i--) {
      const ev = evs[i];
      html += `<div class="log-line ${ev.kind || 'info'}">
        <span class="lt">${ev.t.toFixed(2)}s</span><span class="msg">${ev.text}</span></div>`;
    }
    $('logList').innerHTML = html;
  }

  // ------------------------------------------------------------------ 绘图工具
  function setupCanvas(cv) {
    const rect = cv.getBoundingClientRect();
    const d = window.devicePixelRatio || 1;
    const w = Math.max(10, rect.width), h = Math.max(10, rect.height);
    const bw = Math.round(w * d), bh = Math.round(h * d);
    if (cv.width !== bw || cv.height !== bh) { cv.width = bw; cv.height = bh; }
    const ctx = cv.getContext('2d');
    ctx.setTransform(d, 0, 0, d, 0, 0);
    return { ctx, w, h };
  }
  function roundRect(ctx, x, y, w, h, r) {
    const rr = Math.min(r, Math.abs(w) / 2, Math.abs(h) / 2);
    ctx.beginPath();
    ctx.moveTo(x + rr, y);
    ctx.arcTo(x + w, y, x + w, y + h, rr);
    ctx.arcTo(x + w, y + h, x, y + h, rr);
    ctx.arcTo(x, y + h, x, y, rr);
    ctx.arcTo(x, y, x + w, y, rr);
    ctx.closePath();
  }
  function drawChip(ctx, text, x, y, fg) {
    ctx.save();
    ctx.font = `600 11px ${FONT}`;
    const tw = ctx.measureText(text).width;
    const bh = 19;
    roundRect(ctx, x, y - bh / 2, tw + 12, bh, 6);
    ctx.fillStyle = 'rgba(15,23,42,0.86)'; ctx.fill();
    ctx.strokeStyle = fg; ctx.lineWidth = 1; ctx.stroke();
    ctx.fillStyle = fg; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    ctx.fillText(text, x + 6, y + 0.5);
    ctx.restore();
  }

  // ------------------------------------------------------------------ 俯视图
  function drawArena(s) {
    if (!state.meta) return;
    const cv = $('arenaCanvas');
    const { ctx, w, h } = setupCanvas(cv);
    const meta = state.meta;
    const A = meta.arena, W = A.width, H = A.height;
    const pad = 14;
    const scale = Math.min((w - 2 * pad) / W, (h - 2 * pad) / H);
    const ox = (w - W * scale) / 2, oy = (h - H * scale) / 2;
    const X = (x) => ox + x * scale;
    const Y = (y) => oy + (H - y) * scale;
    const lw = A.lineWidth * scale;

    ctx.clearRect(0, 0, w, h);

    // 场地底色
    const grad = ctx.createLinearGradient(0, Y(H), 0, Y(0));
    grad.addColorStop(0, '#fafcff');
    grad.addColorStop(1, '#e9eff8');
    ctx.fillStyle = grad;
    ctx.fillRect(X(0), Y(H), W * scale, H * scale);

    // 50cm 网格
    ctx.lineWidth = 1;
    ctx.strokeStyle = 'rgba(100,116,139,0.15)';
    for (let gx = 50; gx < W; gx += 50) {
      ctx.beginPath(); ctx.moveTo(X(gx), Y(0)); ctx.lineTo(X(gx), Y(H)); ctx.stroke();
    }
    for (let gy = 50; gy < H; gy += 50) {
      ctx.beginPath(); ctx.moveTo(X(0), Y(gy)); ctx.lineTo(X(W), Y(gy)); ctx.stroke();
    }

    // 场地边界（安全网）
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = Math.max(2.5, 3.2 * (scale / 1.5));
    ctx.strokeRect(X(0), Y(H), W * scale, H * scale);

    // 黑色循线轨迹
    ctx.beginPath();
    A.track.forEach(([x, y], i) => { if (i === 0) ctx.moveTo(X(x), Y(y)); else ctx.lineTo(X(x), Y(y)); });
    ctx.closePath();
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = Math.max(2.2, lw);
    ctx.lineJoin = 'round';
    ctx.stroke();

    // A 点出发标识横线（40cm）
    const [s0, s1] = A.startLine;
    ctx.beginPath();
    ctx.moveTo(X(s0[0]), Y(s0[1])); ctx.lineTo(X(s1[0]), Y(s1[1]));
    ctx.lineWidth = Math.max(2.2, lw);
    ctx.stroke();

    // 起降点 H 双圆（Ø75 / Ø50）
    const [hx, hy] = A.H;
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = Math.max(1.6, lw * 0.8);
    for (const r of [A.HOuterR, A.HInnerR]) {
      ctx.beginPath(); ctx.arc(X(hx), Y(hy), r * scale, 0, Math.PI * 2); ctx.stroke();
    }

    // 点位与字母
    ctx.fillStyle = '#0f172a';
    for (const p of [A.A, A.B, A.C, A.D]) {
      ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), Math.max(2.4, 2.0 * scale), 0, Math.PI * 2); ctx.fill();
    }
    const fs = Math.max(12, Math.round(15 * scale / 1.55));
    ctx.fillStyle = '#0f172a';
    ctx.font = `700 ${fs}px ${FONT}`;
    const putLabel = (text, p, dxcm, dycm, align) => {
      ctx.save(); ctx.textAlign = align; ctx.textBaseline = 'middle';
      ctx.fillText(text, X(p[0]) + dxcm * scale, Y(p[1]) + dycm * scale);
      ctx.restore();
    };
    putLabel('A', A.A, 6, 10, 'left');
    putLabel('B', A.B, -7, -2, 'right');
    putLabel('C', A.C, 8, -2, 'left');
    putLabel('D', A.D, -8, -2, 'right');
    ctx.save();
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillStyle = '#475569';
    ctx.font = `700 ${Math.max(11, fs - 2)}px ${FONT}`;
    ctx.fillText('H', X(hx), Y(hy));
    ctx.restore();

    // 相机视场（sensor 模式或画面上提示）
    if (s.drone.airborne && s.camRadius > 2) {
      ctx.save();
      ctx.setLineDash([5, 5]);
      ctx.strokeStyle = 'rgba(37,99,235,0.55)';
      ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.arc(X(s.drone.x), Y(s.drone.y), s.camRadius * scale, 0, Math.PI * 2); ctx.stroke();
      ctx.restore();
    }

    // 无人机航迹
    if (state.trailDrone.length > 1) {
      ctx.beginPath();
      state.trailDrone.forEach(([x, y], i) => i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)));
      ctx.strokeStyle = 'rgba(217,119,6,0.45)';
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    // 伴飞连线
    if (s.escort) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = 'rgba(5,150,105,0.9)';
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(X(s.drone.x), Y(s.drone.y)); ctx.lineTo(X(s.car.x), Y(s.car.y)); ctx.stroke();
      ctx.restore();
    }

    // ---------------- 小车平台 ----------------
    const car = s.car;
    const size = meta.car.platformSize * scale;
    ctx.save();
    ctx.translate(X(car.x), Y(car.y));
    ctx.rotate(-car.heading);
    // 车身 / 平台
    roundRect(ctx, -size / 2, -size / 2, size, size, 6);
    ctx.fillStyle = 'rgba(37,99,235,0.14)'; ctx.fill();
    ctx.strokeStyle = '#2563eb'; ctx.lineWidth = 2; ctx.stroke();
    // 车头方向
    ctx.beginPath();
    ctx.moveTo(size / 2 + 2, -6); ctx.lineTo(size / 2 + 13, 0); ctx.lineTo(size / 2 + 2, 6); ctx.closePath();
    ctx.fillStyle = '#2563eb'; ctx.fill();
    // 平台同心圆 Ø50 / Ø30 与十字
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = Math.max(1.3, 1.6 * scale);
    for (const r of [meta.car.outerR, meta.car.innerR]) {
      ctx.beginPath(); ctx.arc(0, 0, r * scale, 0, Math.PI * 2); ctx.stroke();
    }
    const ro = meta.car.outerR * scale;
    ctx.beginPath();
    ctx.moveTo(-ro, 0); ctx.lineTo(ro, 0);
    ctx.moveTo(0, -ro); ctx.lineTo(0, ro);
    ctx.stroke();
    ctx.restore();

    // ---------------- 抛投物 ----------------
    const p = s.payload;
    if (state.trailPayload.length > 1) {
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      state.trailPayload.forEach(([x, y], i) => i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)));
      ctx.strokeStyle = 'rgba(239,68,68,0.65)'; ctx.lineWidth = 1.4; ctx.stroke();
      ctx.restore();
    }
    if (p.state !== 'carried') {
      const px = X(p.x), py = Y(p.y);
      if (p.state !== 'falling') {
        ctx.beginPath(); ctx.arc(px, py, 10, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(239,68,68,0.55)'; ctx.lineWidth = 1.5; ctx.stroke();
      }
      ctx.beginPath(); ctx.arc(px, py, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = '#ef4444'; ctx.fill();
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.5; ctx.stroke();
      if (p.state === 'rest_car' && p.d != null) {
        const hit = p.d <= meta.scoring.hitRadius;
        drawChip(ctx, `落点偏差 ${p.d.toFixed(1)}cm`, px + 10, py - 14, hit ? '#34d399' : '#fbbf24');
      }
    }

    // ---------------- 无人机 ----------------
    const d = s.drone;
    ctx.save();
    ctx.translate(X(d.x), Y(d.y));
    ctx.rotate(-d.yaw);
    const arm = Math.max(7.5, 10 * scale);
    ctx.strokeStyle = '#b45309';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(-arm, -arm); ctx.lineTo(arm, arm);
    ctx.moveTo(-arm, arm); ctx.lineTo(arm, -arm);
    ctx.stroke();
    for (const [sx, sy] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
      ctx.beginPath(); ctx.arc(sx * arm, sy * arm, arm * 0.62, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(245,158,11,0.25)'; ctx.fill();
      ctx.strokeStyle = '#d97706'; ctx.lineWidth = 1.7; ctx.stroke();
    }
    ctx.beginPath(); ctx.arc(0, 0, arm * 0.55, 0, Math.PI * 2);
    ctx.fillStyle = '#f59e0b'; ctx.fill();
    ctx.strokeStyle = '#92400e'; ctx.lineWidth = 1.4; ctx.stroke();
    // 机头指示
    ctx.beginPath(); ctx.moveTo(arm * 0.55, 0); ctx.lineTo(arm * 1.2, 0);
    ctx.strokeStyle = '#92400e'; ctx.lineWidth = 2; ctx.stroke();
    ctx.restore();
    if (d.attached) {
      ctx.beginPath(); ctx.arc(X(d.x), Y(d.y), arm * 1.9, 0, Math.PI * 2);
      ctx.strokeStyle = 'rgba(52,211,153,0.85)'; ctx.lineWidth = 2; ctx.stroke();
    }
    if (d.airborne || d.attached) {
      drawChip(ctx, `z=${d.z.toFixed(0)}cm`, X(d.x) + 13, Y(d.y) - 15, '#fbbf24');
    }

    // 比例尺
    ctx.save();
    ctx.strokeStyle = '#64748b'; ctx.fillStyle = '#64748b';
    ctx.lineWidth = 2;
    const sbx = X(0) + 8, sby = Y(0) - 9, sbw = 50 * scale;
    ctx.beginPath(); ctx.moveTo(sbx, sby); ctx.lineTo(sbx + sbw, sby);
    ctx.moveTo(sbx, sby - 3); ctx.lineTo(sbx, sby + 3);
    ctx.moveTo(sbx + sbw, sby - 3); ctx.lineTo(sbx + sbw, sby + 3); ctx.stroke();
    ctx.font = `10px ${FONT}`; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
    ctx.fillText('50cm', sbx + sbw + 6, sby + 4);
    ctx.restore();
  }

  // ------------------------------------------------------------------ 高度剖面
  function drawSide(s) {
    if (!state.meta) return;
    const cv = $('sideCanvas');
    const { ctx, w, h } = setupCanvas(cv);
    const meta = state.meta;
    const maxAlt = 250;
    const padL = 26, padR = 14, padT = 8, padB = 18;
    const X = (z) => padL + (w - padL - padR) * (Math.max(0, Math.min(maxAlt, z)) / maxAlt);
    const axisY = h - padB;
    const rowY = axisY - 38;

    ctx.clearRect(0, 0, w, h);

    // 刻度
    ctx.lineWidth = 1;
    ctx.font = `10px ${FONT}`;
    for (let z = 0; z <= 250; z += 50) {
      ctx.strokeStyle = 'rgba(148,163,184,0.22)';
      ctx.beginPath(); ctx.moveTo(X(z), padT); ctx.lineTo(X(z), axisY); ctx.stroke();
      ctx.fillStyle = '#7c8fb0'; ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      ctx.fillText(String(z), X(z), axisY + 4);
    }
    ctx.fillStyle = '#5c6f8f'; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
    ctx.fillText('高度/cm', 2, axisY + 4);

    // 巡航高度带 150±10
    const lo = meta.drone.cruiseAlt - meta.drone.cruiseTol;
    const hi = meta.drone.cruiseAlt + meta.drone.cruiseTol;
    ctx.fillStyle = 'rgba(52,211,153,0.13)';
    ctx.fillRect(X(lo), padT, X(hi) - X(lo), axisY - padT);
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = 'rgba(52,211,153,0.65)';
    ctx.beginPath(); ctx.moveTo(X(lo), padT); ctx.lineTo(X(lo), axisY);
    ctx.moveTo(X(hi), padT); ctx.lineTo(X(hi), axisY); ctx.stroke();
    ctx.restore();
    ctx.fillStyle = 'rgba(52,211,153,0.85)'; ctx.textAlign = 'right'; ctx.textBaseline = 'top';
    ctx.fillText('绿带 = 150±10cm 巡航高度', w - padR, 2);

    // 地面基线与安全网
    ctx.strokeStyle = '#475569'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(padL, axisY); ctx.lineTo(w - padR, axisY); ctx.stroke();
    ctx.save(); ctx.setLineDash([3, 3]); ctx.strokeStyle = 'rgba(148,163,184,0.5)';
    ctx.beginPath(); ctx.moveTo(X(250), padT); ctx.lineTo(X(250), axisY); ctx.stroke(); ctx.restore();

    // 小车平台（高度 0 ~ 20cm）
    const top = meta.car.platformTop;
    const px0 = X(0), px1 = Math.max(X(top), px0 + 7);
    roundRect(ctx, px0 - 4, rowY - 9, px1 - px0 + 8, 18, 4);
    ctx.fillStyle = 'rgba(96,165,250,0.42)'; ctx.fill();
    ctx.strokeStyle = '#60a5fa'; ctx.lineWidth = 1.2; ctx.stroke();
    ctx.fillStyle = '#93c5fd'; ctx.font = `10px ${FONT}`; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
    ctx.fillText('小车平台', px0 - 4, rowY - 12);

    // 抛投物
    const p = s.payload;
    if (p.state === 'falling' || p.state === 'rest_car' || p.state === 'rest_ground') {
      ctx.beginPath(); ctx.arc(X(p.z), rowY, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = '#ef4444'; ctx.fill();
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.2; ctx.stroke();
    }

    // 无人机（侧视小图标）
    const z = s.drone.z;
    const dx = X(z);
    ctx.save();
    ctx.translate(dx, rowY);
    // 机臂 / 旋翼
    ctx.strokeStyle = '#f59e0b'; ctx.fillStyle = '#f59e0b'; ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-11, -9); ctx.lineTo(11, -9);
    ctx.moveTo(-9, -9); ctx.lineTo(-5, 0);
    ctx.moveTo(9, -9); ctx.lineTo(5, 0);
    ctx.stroke();
    ctx.beginPath(); ctx.ellipse(-12, -10, 6, 2, 0, 0, Math.PI * 2); ctx.fill();
    ctx.beginPath(); ctx.ellipse(12, -10, 6, 2, 0, 0, Math.PI * 2); ctx.fill();
    roundRect(ctx, -6, -3, 12, 7, 3);
    ctx.fillStyle = '#fbbf24'; ctx.fill();
    ctx.strokeStyle = '#92400e'; ctx.lineWidth = 1.2; ctx.stroke();
    ctx.restore();
    ctx.fillStyle = '#fbbf24'; ctx.font = `600 10.5px ${FONT}`; ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
    ctx.fillText(`无人机 ${z.toFixed(1)}cm`, dx, rowY - 16);
  }

  // ------------------------------------------------------------------ 启动
  async function boot() {
    try { await loadMeta(); } catch (e) { setTimeout(boot, 700); return; }
    poll();
  }
  boot();
})();
