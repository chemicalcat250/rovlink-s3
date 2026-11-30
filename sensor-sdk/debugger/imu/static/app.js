/* ==========================================================================
   IMU 实时调试台 —— 前端逻辑
   --------------------------------------------------------------------------
   本文件只做「展示」。协议解析全部在服务端的 imu_protocol.py 里完成，
   前端拿到的已经是物理量（g / rad/s / rad/s^2 / rad）。
   ========================================================================== */
(() => {
'use strict';

const $  = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const R2D = 180 / Math.PI;
const D2R = Math.PI / 180;

const COLORS = ['#ff5f7a', '#2ee6a8', '#4aa8ff'];
const COLORS_EULER = ['#ff5f7a', '#ffc94a', '#9d7bff'];

const fmt = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : '—');
const fmtVec = (arr, d = 2, sep = '  ') =>
  arr && arr.length ? arr.map(v => fmt(v, d).padStart(d + 4)).join(sep) : '—';

/* ======================================================================
   1. 滚动示波器（Canvas，支持自动量程 / 分列抽稀 / 悬停读数）
   ====================================================================== */
class Chart {
  constructor(root, cfg) {
    this.root = root;
    this.cfg = Object.assign({
      colors: COLORS,
      names: ['x', 'y', 'z'],
      unit: '',
      minRange: 1,
      decimals: 2,
    }, cfg);

    this.canvas = $('canvas', root);
    this.ctx = this.canvas.getContext('2d');
    this.wrap = $('.cwrap', root);
    this.vnow = $('.vnow', root);

    this.t = [];
    this.v = [[], [], []];
    this.lastT = 0;
    this.frozen = false;
    this.frozenT = 0;
    this.window = 10;
    this.auto = true;
    this.yMin = 0;
    this.yMax = 0;
    this.ready = false;

    this.hover = null;
    this.tip = document.createElement('div');
    this.tip.className = 'tip hidden';
    this.wrap.appendChild(this.tip);

    this._bindEvents();
    this._resize();

    const ro = new ResizeObserver(() => this._resize());
    ro.observe(this.wrap);
  }

  _bindEvents() {
    const c = this.canvas;
    c.addEventListener('mousemove', (e) => {
      const r = c.getBoundingClientRect();
      this.hover = { x: e.clientX - r.left, y: e.clientY - r.top };
    });
    c.addEventListener('mouseleave', () => {
      this.hover = null;
      this.tip.classList.add('hidden');
    });
  }

  _resize() {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.max(1, this.wrap.clientWidth);
    const h = Math.max(1, this.wrap.clientHeight);
    this.canvas.width = Math.round(w * dpr);
    this.canvas.height = Math.round(h * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.w = w;
    this.h = h;
  }

  setWindow(sec) { this.window = sec; }
  setFrozen(f) {
    this.frozen = f;
    if (f) this.frozenT = this.lastT;
    const btn = $('[data-act="freeze"]', this.root);
    if (btn) { btn.textContent = f ? '继续' : '暂停'; btn.classList.toggle('on', f); }
  }
  reset() {
    this.t.length = 0;
    this.v[0].length = this.v[1].length = this.v[2].length = 0;
    this.yMin = this.yMax = 0;
    this.ready = false;
  }

  push(t, x, y, z) {
    this.t.push(t);
    this.v[0].push(x); this.v[1].push(y); this.v[2].push(z);
    this.lastT = t;
    if (!this.ready) { this.yMin = this.yMax = 0; this.ready = true; }

    // 只保留「时间窗 x3」的数据，60s 窗也不吃内存
    const keep = this.window * 3 + 5;
    const cutT = t - keep;
    if (this.t.length > 512 && this.t[0] < cutT) {
      let i = 0;
      while (i < this.t.length && this.t[i] < cutT) i++;
      if (i > 0) {
        this.t.splice(0, i);
        this.v[0].splice(0, i); this.v[1].splice(0, i); this.v[2].splice(0, i);
      }
    }

    if (this.vnow && !this.frozen) {
      this.vnow.textContent = [x, y, z].map(v => fmt(v, 2)).join(' / ');
    }
  }

  _lowerBound(arr, t) {
    let lo = 0, hi = arr.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (arr[mid] < t) lo = mid + 1; else hi = mid;
    }
    return lo;
  }

  draw() {
    const ctx = this.ctx;
    const w = this.w, h = this.h;
    if (!w || !h) return;
    ctx.clearRect(0, 0, w, h);

    const padL = 46, padR = 10, padT = 8, padB = 17;
    const pw = Math.max(1, w - padL - padR);
    const ph = Math.max(1, h - padT - padB);

    const tEnd = this.frozen ? this.frozenT : this.lastT;
    const tStart = tEnd - this.window;

    // ---------------- 量程 ----------------
    let lo = Infinity, hi = -Infinity;
    const i0 = this._lowerBound(this.t, tStart);
    const n = this.t.length - i0;
    for (let s = 0; s < 3; s++) {
      const arr = this.v[s];
      for (let i = i0; i < arr.length; i++) {
        const val = arr[i];
        if (val < lo) lo = val;
        if (val > hi) hi = val;
      }
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = -1; hi = 1; }

    let half = Math.max((hi - lo) / 2, this.cfg.minRange / 2);
    const mid = (hi + lo) / 2;
    let tLo = mid - half, tHi = mid + half;

    if (this.auto) {
      if (!this.ready) { this.yMin = tLo; this.yMax = tHi; }
      // 平滑跟随，避免曲线上下抽动
      this.yMin += (tLo - this.yMin) * 0.18;
      this.yMax += (tHi - this.yMax) * 0.18;
    } else if (!this._manualSet) {
      this.yMin = tLo; this.yMax = tHi; this._manualSet = true;
    }
    const yLo = this.yMin, yHi = this.yMax;
    const span = Math.max(1e-9, yHi - yLo);

    const yToPx = (val) => padT + (yHi - val) / span * ph;
    const tToPx = (t) => padL + (t - tStart) / this.window * pw;

    // ---------------- 网格 ----------------
    ctx.font = '10px ui-monospace, Consolas, monospace';
    ctx.textBaseline = 'middle';

    const yStep = niceStep(span / 4);
    const yStart = Math.ceil(yLo / yStep) * yStep;
    for (let val = yStart; val <= yHi + 1e-9; val += yStep) {
      const y = yToPx(val);
      const zero = Math.abs(val) < yStep * 0.01;
      ctx.strokeStyle = zero ? '#2e3f52' : '#1c2733';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, Math.round(y) + 0.5);
      ctx.lineTo(padL + pw, Math.round(y) + 0.5);
      ctx.stroke();

      ctx.fillStyle = zero ? '#7b8ea3' : '#4d5d6f';
      ctx.textAlign = 'right';
      ctx.fillText(formatTick(val, yStep), padL - 7, y);
    }

    const tStep = niceStep(this.window / 5);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let tt = Math.ceil(tStart / tStep) * tStep; tt <= tEnd + 1e-9; tt += tStep) {
      const x = tToPx(tt);
      ctx.strokeStyle = '#1c2733';
      ctx.beginPath();
      ctx.moveTo(Math.round(x) + 0.5, padT);
      ctx.lineTo(Math.round(x) + 0.5, padT + ph);
      ctx.stroke();
      ctx.fillStyle = '#4d5d6f';
      ctx.fillText(`${tt.toFixed(tStep < 1 ? 1 : 0)}`, x, padT + ph + 4);
    }

    ctx.strokeStyle = '#2b3a4b';
    ctx.strokeRect(padL + 0.5, padT + 0.5, pw - 1, ph - 1);

    // ---------------- 曲线 ----------------
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();

    if (n === 0 || !this.ready) {
      ctx.fillStyle = '#4d5d6f';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.font = '12px "Segoe UI", sans-serif';
      ctx.fillText('等待数据…', padL + pw / 2, padT + ph / 2);
      ctx.restore();
      return;
    }

    const tArr = this.t;
    const cols = Math.max(1, Math.floor(pw));
    const dense = n > cols * 1.6;

    for (let s = 2; s >= 0; s--) {
      const arr = this.v[s];
      ctx.strokeStyle = this.cfg.colors[s];
      ctx.lineWidth = 1.6;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();

      if (!dense) {
        for (let i = i0; i < arr.length; i++) {
          const x = tToPx(tArr[i]);
          const y = yToPx(arr[i]);
          if (i === i0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        }
      } else {
        // 每像素列取 min/max，画成竖线 —— 长窗口下既快又不丢峰
        let curCol = -1, cMin = 0, cMax = 0, started = false;
        for (let i = i0; i < arr.length; i++) {
          const x = tToPx(tArr[i]);
          const col = Math.round(x);
          const val = arr[i];
          if (col !== curCol) {
            if (curCol >= 0) {
              const yy1 = yToPx(cMin), yy2 = yToPx(cMax);
              if (!started) { ctx.moveTo(curCol, yy1); started = true; }
              else ctx.lineTo(curCol, yy1);
              if (yy2 !== yy1) ctx.lineTo(curCol, yy2);
            }
            curCol = col; cMin = cMax = val;
          } else {
            if (val < cMin) cMin = val;
            if (val > cMax) cMax = val;
          }
        }
        if (curCol >= 0) {
          const yy1 = yToPx(cMin), yy2 = yToPx(cMax);
          if (!started) ctx.moveTo(curCol, yy1); else ctx.lineTo(curCol, yy1);
          if (yy2 !== yy1) ctx.lineTo(curCol, yy2);
        }
      }
      ctx.stroke();
    }
    ctx.restore();

    // ---------------- 悬停 ----------------
    this._drawHover(ctx, { padL, padT, pw, ph, tStart, tToPx, yToPx, span });
  }

  _drawHover(ctx, g) {
    if (!this.hover) { this.tip.classList.add('hidden'); return; }
    const { padL, padT, pw, ph, tStart, tToPx } = g;
    const hx = this.hover.x, hy = this.hover.y;
    if (hx < padL || hx > padL + pw || hy < padT || hy > padT + ph) {
      this.tip.classList.add('hidden');
      return;
    }
    const tAt = tStart + (hx - padL) / pw * this.window;
    let i = this._lowerBound(this.t, tAt);
    if (i >= this.t.length) i = this.t.length - 1;
    if (i < 0) return;
    if (i > 0 && Math.abs(this.t[i - 1] - tAt) < Math.abs(this.t[i] - tAt)) i--;

    const x = tToPx(this.t[i]);
    ctx.strokeStyle = '#3d5164';
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(x, padT);
    ctx.lineTo(x, padT + ph);
    ctx.stroke();
    ctx.setLineDash([]);

    const lines = [`t ${this.t[i].toFixed(2)} s`];
    for (let s = 0; s < 3; s++) {
      const val = this.v[s][i];
      const y = g.yToPx(val);
      ctx.fillStyle = this.cfg.colors[s];
      ctx.beginPath();
      ctx.arc(x, y, 2.6, 0, Math.PI * 2);
      ctx.fill();
      lines.push(`${this.cfg.names[s]} ${val.toFixed(this.cfg.decimals)} ${this.cfg.unit}`);
    }
    this.tip.textContent = lines.join('\n');
    this.tip.classList.remove('hidden');
    const tw = this.tip.offsetWidth;
    this.tip.style.left = `${x + 12 + tw > this.w ? x - tw - 12 : x + 12}px`;
    this.tip.style.top = `${Math.max(4, Math.min(ph - 40, hy - 10))}px`;
  }
}

/* ======================================================================
   2. 小工具
   ====================================================================== */
function niceStep(raw) {
  if (!(raw > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const n = raw / p;
  let s;
  if (n <= 1) s = 1;
  else if (n <= 2) s = 2;
  else if (n <= 2.5) s = 2.5;
  else if (n <= 5) s = 5;
  else s = 10;
  return s * p;
}

function formatTick(v, step) {
  const dec = step >= 1 ? 0 : Math.min(4, Math.ceil(-Math.log10(step)));
  let s = v.toFixed(dec);
  if (s === '-0' || s === '-0.0') s = '0';
  if (Math.abs(v) >= 1000) s = v.toFixed(0);
  return s;
}

/* ======================================================================
   3. 姿态立方体
   ====================================================================== */
function drawAttitude(canvas, q, eulerRad) {
  const ctx = canvas.getContext('2d');
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const w = canvas.clientWidth || 200, h = canvas.clientHeight || 150;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  // ---- 旋转矩阵：优先用四元数，没有就用欧拉角 ----
  let R;
  if (q && (Math.abs(q[0]) + Math.abs(q[1]) + Math.abs(q[2]) + Math.abs(q[3])) > 0.01) {
    const [qw, qx, qy, qz] = q;
    const n = Math.hypot(qw, qx, qy, qz) || 1;
    const [W, X, Y, Z] = [qw / n, qx / n, qy / n, qz / n];
    R = [
      [1 - 2 * (Y * Y + Z * Z), 2 * (X * Y - W * Z), 2 * (X * Z + W * Y)],
      [2 * (X * Y + W * Z), 1 - 2 * (X * X + Z * Z), 2 * (Y * Z - W * X)],
      [2 * (X * Z - W * Y), 2 * (Y * Z + W * X), 1 - 2 * (X * X + Y * Y)],
    ];
  } else {
    const [r, p, y] = eulerRad || [0, 0, 0];
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    R = [
      [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
      [-sp, cp * sr, cp * cr],
    ];
  }

  // ---- 相机：固定俯视一点点，再做正交投影 ----
  const camX = -22 * D2R, camY = 28 * D2R;
  const cx = Math.cos(camX), sx = Math.sin(camX);
  const cyy = Math.cos(camY), syy = Math.sin(camY);
  const C = [
    [cyy, 0, -syy],
    [-syy * sx, cx, -cyy * sx],
    [syy * cx, sx, cyy * cx],
  ];

  const scale = Math.min(w, h) * 0.30;
  const ox = w / 2, oy = h / 2 + 4;

  const project = (p) => {
    // 先按传感器姿态旋转，再过相机
    const b = [
      R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
      R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
      R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    ];
    const c = [
      C[0][0] * b[0] + C[0][1] * b[1] + C[0][2] * b[2],
      C[1][0] * b[0] + C[1][1] * b[1] + C[1][2] * b[2],
      C[2][0] * b[0] + C[2][1] * b[1] + C[2][2] * b[2],
    ];
    const persp = 1 / (1 - c[2] * 0.28);
    return { x: ox + c[0] * scale * persp, y: oy - c[1] * scale * persp, z: c[2] };
  };

  const s = 0.78;
  const V = [
    [-s, -s, -s], [s, -s, -s], [s, s, -s], [-s, s, -s],
    [-s, -s, s], [s, -s, s], [s, s, s], [-s, s, s],
  ];
  const P = V.map(project);

  const faces = [
    { idx: [0, 1, 2, 3], n: [0, 0, -1], col: '#4aa8ff' },
    { idx: [4, 5, 6, 7], n: [0, 0, 1], col: '#4aa8ff' },
    { idx: [0, 1, 5, 4], n: [0, -1, 0], col: '#2ee6a8' },
    { idx: [3, 2, 6, 7], n: [0, 1, 0], col: '#2ee6a8' },
    { idx: [0, 3, 7, 4], n: [-1, 0, 0], col: '#ff5f7a' },
    { idx: [1, 2, 6, 5], n: [1, 0, 0], col: '#ff5f7a' },
  ];

  const light = [-0.4, 0.7, 0.6];
  const vis = faces.map(f => {
    // 面法线也要跟着姿态转
    const nn = [
      R[0][0] * f.n[0] + R[0][1] * f.n[1] + R[0][2] * f.n[2],
      R[1][0] * f.n[0] + R[1][1] * f.n[1] + R[1][2] * f.n[2],
      R[2][0] * f.n[0] + R[2][1] * f.n[1] + R[2][2] * f.n[2],
    ];
    const cz = f.idx.reduce((a, i) => a + P[i].z, 0) / 4;
    const lit = clamp(nn[0] * light[0] + nn[1] * light[1] + nn[2] * light[2], 0, 1);
    return { f, cz, lit };
  }).sort((a, b) => a.cz - b.cz);

  for (const { f, lit } of vis) {
    const pts = f.idx.map(i => P[i]);
    ctx.beginPath();
    ctx.moveTo(pts[0].x, pts[0].y);
    for (let i = 1; i < 4; i++) ctx.lineTo(pts[i].x, pts[i].y);
    ctx.closePath();
    ctx.fillStyle = hexA(f.col, 0.10 + lit * 0.34);
    ctx.fill();
    ctx.strokeStyle = hexA(f.col, 0.35 + lit * 0.5);
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  // ---- 机体轴 ----
  const axes = [
    { v: [1.25, 0, 0], col: '#ff5f7a', name: 'X' },
    { v: [0, 1.25, 0], col: '#2ee6a8', name: 'Y' },
    { v: [0, 0, 1.25], col: '#4aa8ff', name: 'Z' },
  ];
  const O = project([0, 0, 0]);
  for (const a of axes) {
    const E = project(a.v);
    ctx.strokeStyle = a.col;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(O.x, O.y);
    ctx.lineTo(E.x, E.y);
    ctx.stroke();
    ctx.fillStyle = a.col;
    ctx.font = '600 10px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(a.name, E.x + (E.x - O.x) * 0.10, E.y + (E.y - O.y) * 0.10);
  }
}

function hexA(hex, a) {
  const n = parseInt(hex.slice(1), 16);
  return `rgba(${(n >> 16) & 255},${(n >> 8) & 255},${n & 255},${a})`;
}

/* ======================================================================
   4. 应用主体
   ====================================================================== */
const App = {
  es: null,
  connected: false,
  t0: null,
  latest: null,
  pausedAll: false,
  charts: {},
  alphaHits: 0,
  alphaTotal: 0,
  samplesSinceState: 0,
  rawOn: false,
  rawCursor: 0,
  rawLines: [],
  recording: false,
  recRows: [],
  recStart: null,
  lastUiUpdate: 0,
  bannerTimer: null,

  init() {
    this.buildCharts();
    this.bindUi();
    this.refreshPorts();
    this.connectStream();
    requestAnimationFrame(() => this.loop());
  },

  buildCharts() {
    const defs = {
      accel: { unit: 'g', decimals: 3, minRange: 0.4, colors: COLORS, names: ['X', 'Y', 'Z'] },
      gyro: { unit: '°/s', decimals: 1, minRange: 4, colors: COLORS, names: ['X', 'Y', 'Z'] },
      alpha: { unit: '°/s²', decimals: 1, minRange: 10, colors: COLORS, names: ['X', 'Y', 'Z'] },
      euler: { unit: '°', decimals: 1, minRange: 6, colors: COLORS_EULER, names: ['Roll', 'Pitch', 'Yaw'] },
    };
    for (const [key, cfg] of Object.entries(defs)) {
      const root = $(`[data-chart="${key}"]`);
      const ch = new Chart(root, cfg);
      this.charts[key] = ch;

      $('[data-act="freeze"]', root).addEventListener('click', () => ch.setFrozen(!ch.frozen));
      $('[data-act="reset"]', root).addEventListener('click', () => ch.reset());
    }
  },

  /* ----------------------------- 连接 ----------------------------- */
  async api(path, body) {
    const opt = body === undefined ? {} : {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    };
    const r = await fetch(path, opt);
    return r.json();
  },

  async refreshPorts() {
    const sel = $('#portSel');
    try {
      const r = await this.api('api/ports');
      const ports = r.ports || [];
      sel.innerHTML = '';
      if (!ports.length) {
        sel.innerHTML = '<option value="">（无串口）</option>';
      } else {
        for (const p of ports) {
          const o = document.createElement('option');
          o.value = p.port;
          o.textContent = `${p.port} — ${p.description || '未知设备'}`;
          sel.appendChild(o);
        }
      }
    } catch (e) {
      sel.innerHTML = '<option value="">（读取失败）</option>';
    }
  },

  async toggleConnect() {
    if (this.connected) {
      this.connected = false;
      this.setLinkPill(false);
      await this.api('api/disconnect', {});
      this.showBanner('已断开。', false);
      return;
    }
    const simulate = $('#simChk').checked;
    const port = $('#portSel').value;
    const baud = parseInt($('#baudSel').value, 10);
    if (!simulate && !port) {
      this.showBanner('请先选择一个串口（或勾选「模拟」）。', true);
      return;
    }
    const btn = $('#connectBtn');
    btn.disabled = true;
    const r = await this.api('api/connect', { port, baud, simulate });
    btn.disabled = false;
    if (!r.ok) {
      this.showBanner(`连接失败：${r.error || '未知错误'}`, true);
      return;
    }
    this.resetData();
    this.connected = true;
    this.setLinkPill(true, simulate ? '模拟器' : `${port} @ ${baud}`);
    this.showBanner(simulate ? '已连接模拟器（假数据）。' : `已连接 ${port}。若 5 秒内没有曲线，检查波特率与接线。`, false);
  },

  resetData() {
    this.t0 = null;
    this.latest = null;
    this.alphaHits = this.alphaTotal = 0;
    for (const c of Object.values(this.charts)) c.reset();
  },

  setLinkPill(on, text) {
    const p = $('#pillLink');
    p.classList.toggle('on', on);
    p.classList.toggle('bad', !on);
    p.querySelector('b').textContent = on ? (text || '已连接') : '未连接';
    $('#connectBtn').textContent = on ? '断开' : '连接';
    $('#connectBtn').classList.toggle('on', on);
    $('#portSel').disabled = on;
    $('#baudSel').disabled = on;
    $('#simChk').disabled = on;
  },

  /* ----------------------------- SSE ----------------------------- */
  connectStream() {
    if (!window.EventSource) {
      this.showBanner('浏览器不支持 EventSource，请用 Chrome / Edge。', true);
      return;
    }
    const es = new EventSource('api/stream');
    this.es = es;

    es.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch (e) { return; }
      if (msg.type === 'batch') {
        this.onSamples(msg.samples, msg.stats, msg.hint);
      } else if (msg.type === 'state') {
        this.onState(msg.state);
      } else if (msg.type === 'idle') {
        this.onStats(msg.stats);
      }
    };
    es.onerror = () => {
      this.setLinkPill(false);
      this.showBanner('与调试服务断开了，正在重连…（服务端还在跑的话会自动恢复）', true);
    };
    es.onopen = () => { $('#banner').classList.add('hidden'); };
  },

  onState(state) {
    if (!state) return;
    this.onStats(state.stats);
    if (state.version) $('#verText').textContent = `固件 ${state.version.text}`;
  },

  onSamples(samples, stats, hint) {
    if (hint === 'resync') this.resetData();
    if (!samples || !samples.length) { this.onStats(stats); return; }

    if (this.t0 === null) this.t0 = samples[0].t;
    const C = this.charts;

    for (const s of samples) {
      const t = (s.t - this.t0) / 1e6;
      if (!this.pausedAll) {
        C.accel.push(t, s.a[0], s.a[1], s.a[2]);
        C.gyro.push(t, s.g[0] * R2D, s.g[1] * R2D, s.g[2] * R2D);
        C.alpha.push(t, s.al[0] * R2D, s.al[1] * R2D, s.al[2] * R2D);
        C.euler.push(t, s.e[0] * R2D, s.e[1] * R2D, s.e[2] * R2D);
      }
      this.latest = s;
      this.alphaTotal++;
      if (s.av) this.alphaHits++;
      if (this.recording) this.recordRow(t, s);
    }

    // 比例只在最近 ~500 个样本上统计，避免刚连接时被首帧拖低
    if (this.alphaTotal > 500) {
      this.alphaHits *= 0.5; this.alphaTotal *= 0.5;
    }
    this.onStats(stats);
  },

  onStats(st) {
    if (!st) return;
    const rate = st.rate || 0;
    $('#pillRate').textContent = `${rate.toFixed(1)} Hz`;

    const errEl = $('#pillErr');
    const errs = (st.chkErr || 0) + (st.lenErr || 0);
    errEl.textContent = `错 ${st.chkErr || 0} / ${st.lenErr || 0}`;
    errEl.classList.toggle('bad', errs > 0);

    if (this.alphaTotal > 10) {
      const pct = this.alphaHits / this.alphaTotal * 100;
      const p = $('#pillAlpha');
      p.textContent = `α 有效 ${pct.toFixed(0)}%`;
      p.classList.toggle('warn', pct < 90);
    }

    if (st.connected !== undefined) {
      const wasConnected = this.connected;
      this.connected = !!st.connected;
      if (this.connected && !wasConnected && st.link) {
        this.setLinkPill(true, st.link.label);
      } else if (!this.connected && wasConnected) {
        this.setLinkPill(false);
      }
    }

    // 统计面板
    $('#stRate').textContent = `${rate.toFixed(1)} Hz`;
    $('#stFrames').textContent = st.frames || 0;
    $('#stRaw').textContent = st.raw || 0;
    $('#stEuler').textContent = st.euler || 0;
    $('#stQuat').textContent = st.quat || 0;
    $('#stBaro').textContent = st.baro || 0;
    $('#stChk').textContent = st.chkErr || 0;
    $('#stLen').textContent = st.lenErr || 0;
    $('#stDec').textContent = st.decErr || 0;
    $('#stBytes').textContent = st.bytesIn || 0;
    $('#stChk').classList.toggle('bad', (st.chkErr || 0) > 0);
    $('#stLen').classList.toggle('bad', (st.lenErr || 0) > 0);

    if (st.link) {
      $('#linkText').textContent = st.link.label || '';
    } else {
      $('#linkText').textContent = '未连接';
    }

    if (st.config) this.onConfig(st.config);
    if (st.version !== undefined && st.version) $('#verText').textContent = `固件 ${st.version}`;
  },

  onConfig(cfg) {
    const db = cfg.gyroDeadband || 0;
    const lpf = cfg.alphaLowpassHz || 0;
    if (document.activeElement !== $('#dbRange')) {
      $('#dbRange').value = db;
      $('#dbOut').textContent = db.toFixed(3);
    }
    if (document.activeElement !== $('#lpfRange')) {
      $('#lpfRange').value = lpf;
      $('#lpfOut').textContent = lpf ? `${lpf.toFixed(0)} Hz` : '关';
    }
    if (cfg.bias) {
      $('#biasOut').textContent = cfg.bias.map(v => fmt(v, 4)).join(', ');
    }
    const [got, total] = cfg.calibProgress || [0, 0];
    $('#biasBar').style.width = total ? `${(got / total * 100).toFixed(0)}%` : '0%';
    if (cfg.calibrating) {
      $('#biasBtn').textContent = `校准中 ${got}/${total}…`;
      $('#biasBtn').disabled = true;
    } else {
      $('#biasBtn').textContent = '静止校准零偏';
      $('#biasBtn').disabled = false;
    }
  },

  /* --------------------------- 渲染循环 --------------------------- */
  loop() {
    const now = performance.now();
    for (const c of Object.values(this.charts)) c.draw();

    if (this.latest && now - this.lastUiUpdate > 90) {
      this.lastUiUpdate = now;
      this.updateReadout(this.latest);
    }
    requestAnimationFrame(() => this.loop());
  },

  updateReadout(s) {
    const set = (k, v) => { const el = $(`[data-cell="${k}"]`); if (el) el.textContent = v; };
    set('accel', fmtVec(s.a, 3));
    set('gyroDeg', fmtVec(s.g.map(v => v * R2D), 1));
    set('omega', fmtVec(s.o, 4));
    set('alphaRaw', `${fmtVec(s.al, 3)}${s.av ? '' : '  (无效)'}`);
    set('eulerDeg', fmtVec(s.e.map(v => v * R2D), 1));
    set('quat', s.q.map(v => fmt(v, 3)).join(' '));
    set('lsbA', fmtVec(s.lsb.a, 0, ' '));
    set('lsbG', fmtVec(s.lsb.g, 0, ' '));
    const b = this.baro || null;
    set('baro', b ? `${fmt(b.height, 2)} m / ${fmt(b.temperature, 1)} ℃ / ${fmt(b.pressure, 0)} Pa` : '无（六轴模块）');

    $('#stDt').textContent = s.dt ? `${(s.dt * 1000).toFixed(2)} ms` : '—';
    drawAttitude($('#attCanvas'), s.q, s.e);

    const [r, p, y] = s.e.map(v => v * R2D);
    $('#attHint').textContent = `R ${fmt(r, 1)}°  P ${fmt(p, 1)}°  Y ${fmt(y, 1)}°`;
  },

  /* ---------------------------- 录制 ---------------------------- */
  recordRow(t, s) {
    this.recRows.push([
      t.toFixed(4), s.s,
      ...s.a.map(v => v.toFixed(5)),
      ...s.g.map(v => (v * R2D).toFixed(3)),
      ...s.o.map(v => v.toFixed(5)),
      ...s.al.map(v => v.toFixed(4)),
      s.av ? 1 : 0,
      ...s.e.map(v => (v * R2D).toFixed(3)),
      ...s.q.map(v => v.toFixed(5)),
    ]);
  },

  toggleRecord() {
    const btn = $('#recBtn');
    if (!this.recording) {
      this.recording = true;
      this.recRows = [];
      btn.textContent = '停止录制';
      btn.classList.add('on');
      $('#recHint').textContent = '录制中 0 行';
      $('#dlBtn').disabled = true;
    } else {
      this.recording = false;
      btn.textContent = '开始录制';
      btn.classList.remove('on');
      $('#recHint').textContent = `已录 ${this.recRows.length} 行`;
      $('#dlBtn').disabled = this.recRows.length === 0;
    }
  },

  downloadCsv() {
    if (!this.recRows.length) return;
    const head = '# IMU 录制 — t 为相对第一帧的秒数；accel[g]；gyro[deg/s]；omega[rad/s]；alpha[rad/s^2]；euler[deg]；quat[w x y z]\n'
      + 't,seq,ax,ay,az,gx,gy,gz,omx,omy,omz,alx,aly,alz,alv,roll,pitch,yaw,qw,qx,qy,qz\n';
    const body = this.recRows.map(r => r.join(',')).join('\n');
    const blob = new Blob([head + body], { type: 'text/csv;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `imu_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.csv`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  },

  /* --------------------------- 原始帧 --------------------------- */
  toggleRaw() {
    this.rawOn = !this.rawOn;
    const btn = $('#rawToggle');
    btn.textContent = this.rawOn ? '隐藏' : '显示';
    btn.classList.toggle('on', this.rawOn);
    if (!this.rawOn) {
      $('#rawLog').textContent = '未开启';
    } else {
      this.rawLines = [];
      $('#rawLog').textContent = '';
      this.pollRaw();
    }
  },

  async pollRaw() {
    if (!this.rawOn) return;
    try {
      const r = await this.api(`/api/raw?cursor=${this.rawCursor}&limit=120`);
      this.rawCursor = r.cursor;
      for (const f of r.frames) {
        const cls = f.dir === 'tx' ? 'tx' : `f${f.func.toString(16).padStart(2, '0')}`;
        this.rawLines.push(
          `<span class="idx">${String(f.n).padStart(6, ' ')}</span> `
          + `<span class="${cls}">${f.dir === 'tx' ? '→' : '←'} 0x${f.func.toString(16).padStart(2, '0').toUpperCase()} ${f.hex}</span>`
        );
      }
      if (this.rawLines.length > 260) this.rawLines.splice(0, this.rawLines.length - 260);
      const box = $('#rawLog');
      const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 24;
      box.innerHTML = this.rawLines.join('\n');
      if (atBottom) box.scrollTop = box.scrollHeight;
    } catch (e) { /* 忽略 */ }
    setTimeout(() => this.pollRaw(), 220);
  },

  /* --------------------------- 横幅 --------------------------- */
  showBanner(text, isErr) {
    const b = $('#banner');
    b.textContent = text;
    b.classList.remove('hidden');
    b.classList.toggle('err', !!isErr);
    clearTimeout(this.bannerTimer);
    this.bannerTimer = setTimeout(() => b.classList.add('hidden'), isErr ? 9000 : 4500);
  },

  /* --------------------------- 事件绑定 --------------------------- */
  bindUi() {
    $('#connectBtn').addEventListener('click', () => this.toggleConnect());
    $('#refreshPorts').addEventListener('click', () => this.refreshPorts());

    $('#pauseAll').addEventListener('click', (e) => {
      this.pausedAll = !this.pausedAll;
      e.target.textContent = this.pausedAll ? '继续' : '暂停';
      e.target.classList.toggle('on', this.pausedAll);
      for (const c of Object.values(this.charts)) c.setFrozen(this.pausedAll);
    });

    $('#clearAll').addEventListener('click', () => {
      this.t0 = null;
      for (const c of Object.values(this.charts)) c.reset();
    });

    $('#windowSel').addEventListener('change', (e) => {
      const w = parseFloat(e.target.value);
      for (const c of Object.values(this.charts)) { c.setWindow(w); c.reset(); }
      this.t0 = this.latest ? this.latest.t : null;
    });

    // ---- 处理参数 ----
    let dbTimer = null;
    $('#dbRange').addEventListener('input', (e) => {
      const v = parseFloat(e.target.value);
      $('#dbOut').textContent = v.toFixed(3);
      clearTimeout(dbTimer);
      dbTimer = setTimeout(() => this.api('api/config', { gyroDeadband: v }), 80);
    });
    let lpfTimer = null;
    $('#lpfRange').addEventListener('input', (e) => {
      const v = parseFloat(e.target.value);
      $('#lpfOut').textContent = v ? `${v.toFixed(0)} Hz` : '关';
      clearTimeout(lpfTimer);
      lpfTimer = setTimeout(() => this.api('api/config', { alphaLowpassHz: v }), 80);
    });

    // ---- 零偏 ----
    $('#biasBtn').addEventListener('click', async () => {
      const r = await this.api('api/bias', { action: 'calibrate', samples: 200 });
      if (r.ok) this.showBanner('开始校准零偏：请让 IMU 保持静止约 2 秒。', false);
    });
    $('#biasClr').addEventListener('click', () => this.api('api/bias', { action: 'clear' }));

    // ---- 指令按钮 ----
    for (const btn of $$('[data-cmd]')) {
      btn.addEventListener('click', async () => {
        const cmd = btn.dataset.cmd;
        let body = { cmd };
        if (cmd === 'set_rate') body.value = parseInt($('#rateSel').value, 10);
        if (cmd === 'set_algo') body.value = parseInt($('#algoSel').value, 10);
        if (cmd === 'raw') body.hex = $('#rawHex').value;
        const r = await this.api('api/command', body);
        if (!r.ok) this.showBanner(`指令失败：${r.error || '未连接'}`, true);
        else {
          btn.classList.add('flash');
          setTimeout(() => btn.classList.remove('flash'), 350);
          if (cmd === 'query_version') setTimeout(() => this.api('api/state').then(s => this.onState(s)), 250);
        }
      });
    }

    // ---- 统计 / 原始帧 / 录制 ----
    $('#resetStats').addEventListener('click', () => this.api('api/reset', {}));
    $('#rawToggle').addEventListener('click', () => this.toggleRaw());
    $('#recBtn').addEventListener('click', () => this.toggleRecord());
    $('#dlBtn').addEventListener('click', () => this.downloadCsv());

    // 键盘：空格暂停
    document.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
      if (e.code === 'Space') { e.preventDefault(); $('#pauseAll').click(); }
    });
  },
};

document.addEventListener('DOMContentLoaded', () => App.init());
window.App = App;
})();
