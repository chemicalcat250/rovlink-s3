/* ==========================================================================
   超声波测距调试台 —— 前端逻辑
   --------------------------------------------------------------------------
   本文件只做「展示」。协议解析、校验、寄存器解码全部在服务端的
   dyp_protocol.py 里完成，前端拿到的已经是 mm / mV / 有效性标记。
   ========================================================================== */
(() => {
'use strict';

const $  = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const fmt = (v, d = 1) => (Number.isFinite(v) ? v.toFixed(d) : '—');
const fmtVec = (arr, d = 1) => (arr && arr.length ? arr.map(v => fmt(v, d)).join(' / ') : '—');

const MODE_NAMES = { auto: '自动', uart: 'UART', modbus: 'Modbus', listen: '监听' };
const VALID_NAMES = ['有效', '无回波', '盲区', '超量程', '非法'];
const VALID_CLASS = ['', 'bad', 'warn', 'bad', 'bad'];

/* ======================================================================
   1. 滚动示波器（Canvas，支持任意条曲线 / 自动量程 / 阈值线 / 悬停读数）
   ====================================================================== */
class Chart {
  constructor(root, cfg) {
    this.root = root;
    this.cfg = Object.assign({
      series: [{ name: 'v', color: '#4aa8ff' }],
      unit: '',
      minRange: 1,
      decimals: 0,
      threshold: null,        // () => mm 或 0，画一条红色虚线
    }, cfg);

    this.canvas = $('canvas', root);
    this.ctx = this.canvas.getContext('2d');
    this.wrap = $('.cwrap', root);
    this.vnow = $('.vnow', root);

    this.t = [];
    this.cols = this.cfg.series.map(() => []);
    this.lastT = 0;
    this.frozen = false;
    this.frozenT = 0;
    this.window = 10;
    this.yMin = 0;
    this.yMax = 0;
    this.ready = false;
    this.alarm = false;

    this.hover = null;
    this.tip = document.createElement('div');
    this.tip.className = 'tip hidden';
    this.wrap.appendChild(this.tip);

    this._bindEvents();
    this._resize();
    new ResizeObserver(() => this._resize()).observe(this.wrap);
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
    for (const c of this.cols) c.length = 0;
    this.yMin = this.yMax = 0;
    this.ready = false;
  }

  push(t, values) {
    this.t.push(t);
    for (let i = 0; i < this.cols.length; i++) {
      const v = values[i];
      this.cols[i].push(Number.isFinite(v) ? v : NaN);
    }
    this.lastT = t;
    if (!this.ready) { this.yMin = this.yMax = 0; this.ready = true; }

    // 只保留「时间窗 x3」的数据
    const cutT = t - (this.window * 3 + 5);
    if (this.t.length > 512 && this.t[0] < cutT) {
      let i = 0;
      while (i < this.t.length && this.t[i] < cutT) i++;
      if (i > 0) {
        this.t.splice(0, i);
        for (const c of this.cols) c.splice(0, i);
      }
    }

    if (this.vnow && !this.frozen) {
      this.vnow.textContent = this.cols
        .map((c, i) => `${this.cfg.series[i].name} ${fmt(c[c.length - 1], this.cfg.decimals)}`)
        .join('  ');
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

    const padL = 52, padR = 10, padT = 8, padB = 17;
    const pw = Math.max(1, w - padL - padR);
    const ph = Math.max(1, h - padT - padB);

    const tEnd = this.frozen ? this.frozenT : this.lastT;
    const tStart = tEnd - this.window;

    // ---------------- 量程 ----------------
    let lo = Infinity, hi = -Infinity;
    const i0 = this._lowerBound(this.t, tStart);
    for (const arr of this.cols) {
      for (let i = i0; i < arr.length; i++) {
        const v = arr[i];
        if (!Number.isFinite(v)) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = -1; hi = 1; }

    // 阈值线不参与量程，除非它离数据不远（否则曲线会被压扁）
    const thr = this.cfg.threshold ? this.cfg.threshold() : 0;
    let half = Math.max((hi - lo) / 2, this.cfg.minRange / 2);
    const mid = (hi + lo) / 2;
    let tLo = mid - half, tHi = mid + half;
    if (thr > 0) {
      if (thr > tHi && thr < tHi + (tHi - tLo) * 0.6) tHi = thr;
      else if (thr < tLo && thr > tLo - (tHi - tLo) * 0.6) tLo = thr;
    }

    // 平滑跟随，避免曲线上下抽动
    if (!this.ready) { this.yMin = tLo; this.yMax = tHi; }
    this.yMin += (tLo - this.yMin) * 0.18;
    this.yMax += (tHi - this.yMax) * 0.18;

    const yLo = this.yMin, yHi = this.yMax;
    const span = Math.max(1e-9, yHi - yLo);
    const yToPx = (v) => padT + (yHi - v) / span * ph;
    const tToPx = (t) => padL + (t - tStart) / this.window * pw;

    // ---------------- 网格 ----------------
    ctx.font = '10px ui-monospace, Consolas, monospace';
    ctx.textBaseline = 'middle';

    const yStep = niceStep(span / 4);
    const yStart = Math.ceil(yLo / yStep) * yStep;
    for (let v = yStart; v <= yHi + 1e-9; v += yStep) {
      const y = yToPx(v);
      const zero = Math.abs(v) < yStep * 0.01;
      ctx.strokeStyle = zero ? '#2e3f52' : '#1c2733';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, Math.round(y) + 0.5);
      ctx.lineTo(padL + pw, Math.round(y) + 0.5);
      ctx.stroke();

      ctx.fillStyle = zero ? '#7b8ea3' : '#4d5d6f';
      ctx.textAlign = 'right';
      ctx.fillText(formatTick(v, yStep), padL - 7, y);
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

    // ---------------- 阈值线 ----------------
    if (thr > 0 && thr >= yLo && thr <= yHi) {
      const y = yToPx(thr);
      ctx.save();
      ctx.strokeStyle = this.alarm ? '#ff5f7a' : '#ffc94a88';
      ctx.lineWidth = 1.2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = this.alarm ? '#ff5f7a' : '#ffc94a';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'bottom';
      ctx.font = '10px ui-monospace, monospace';
      ctx.fillText(`阈值 ${thr.toFixed(0)}`, padL + 4, y - 2);
      ctx.restore();
    }

    // ---------------- 曲线 ----------------
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();

    const n = this.t.length - i0;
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
    const colPx = Math.max(1, Math.floor(pw));
    const dense = n > colPx * 1.6;

    for (let s = this.cols.length - 1; s >= 0; s--) {
      const arr = this.cols[s];
      ctx.strokeStyle = this.cfg.series[s].color;
      ctx.lineWidth = 1.5;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();

      let started = false;
      if (!dense) {
        for (let i = i0; i < arr.length; i++) {
          const v = arr[i];
          if (!Number.isFinite(v)) { started = false; continue; }
          const x = tToPx(tArr[i]);
          const y = yToPx(v);
          if (!started) { ctx.moveTo(x, y); started = true; }
          else ctx.lineTo(x, y);
        }
      } else {
        // 每像素列取 min/max，画成竖线 —— 长窗口下既快又不丢峰
        let curCol = -1, cMin = 0, cMax = 0;
        for (let i = i0; i < arr.length; i++) {
          const v = arr[i];
          if (!Number.isFinite(v)) {
            if (curCol >= 0 && started) ctx.lineTo(curCol, yToPx(cMin));
            curCol = -1; started = false; continue;
          }
          const col = Math.round(tToPx(tArr[i]));
          if (col !== curCol) {
            if (curCol >= 0) {
              const y1 = yToPx(cMin), y2 = yToPx(cMax);
              if (!started) { ctx.moveTo(curCol, y1); started = true; }
              else ctx.lineTo(curCol, y1);
              if (y2 !== y1) ctx.lineTo(curCol, y2);
            }
            curCol = col; cMin = cMax = v;
          } else {
            if (v < cMin) cMin = v;
            if (v > cMax) cMax = v;
          }
        }
        if (curCol >= 0) {
          const y1 = yToPx(cMin), y2 = yToPx(cMax);
          if (!started) ctx.moveTo(curCol, y1); else ctx.lineTo(curCol, y1);
          if (y2 !== y1) ctx.lineTo(curCol, y2);
        }
      }
      ctx.stroke();
    }
    ctx.restore();

    this._drawHover(ctx, { padL, padT, pw, ph, tStart, tToPx, yToPx });
  }

  _drawHover(ctx, g) {
    if (!this.hover) { this.tip.classList.add('hidden'); return; }
    const { padL, padT, pw, ph, tStart, tToPx, yToPx } = g;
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
    for (let s = 0; s < this.cols.length; s++) {
      const v = this.cols[s][i];
      if (!Number.isFinite(v)) continue;
      const y = yToPx(v);
      ctx.fillStyle = this.cfg.series[s].color;
      ctx.beginPath();
      ctx.arc(x, y, 2.6, 0, Math.PI * 2);
      ctx.fill();
      lines.push(`${this.cfg.series[s].name} ${v.toFixed(this.cfg.decimals)} ${this.cfg.unit}`);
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
  if (Math.abs(v) >= 10000) s = v.toFixed(0);
  return s;
}

function parseNum(text, fallback = 0) {
  const s = String(text == null ? '' : text).trim();
  if (!s) return fallback;
  const v = /^0x/i.test(s) ? parseInt(s, 16) : parseInt(s, 10);
  return Number.isFinite(v) ? v : fallback;
}

/* ======================================================================
   3. 应用主体
   ====================================================================== */
const App = {
  es: null,
  connected: false,
  t0: null,
  latest: null,
  pausedAll: false,
  charts: {},
  samplesSinceState: 0,
  rawOn: false,
  rawCursor: 0,
  rawLines: [],
  recording: false,
  recRows: [],
  lastUiUpdate: 0,
  bannerTimer: null,
  stateTimer: null,
  probeTimer: null,
  lastProbeSignature: '',
  profilesReady: false,
  needAutoRead: true,
  thresholdMm: 0,

  init() {
    this.buildCharts();
    this.bindUi();
    this.refreshPorts();
    this.connectStream();
    this.pollState();
    requestAnimationFrame(() => this.loop());
  },

  buildCharts() {
    const defs = {
      distance: {
        unit: 'mm', decimals: 0, minRange: 200,
        series: [
          { name: '原始', color: '#4aa8ff' },
          { name: '滤波', color: '#2ee6a8' },
        ],
        threshold: () => this.thresholdMm,
      },
      echo: {
        unit: 'mm', decimals: 0, minRange: 200,
        series: [
          { name: '回波1', color: '#ff5f7a' },
          { name: '回波2', color: '#ffc94a' },
          { name: '回波3', color: '#9d7bff' },
        ],
      },
      amp: {
        unit: 'mV', decimals: 0, minRange: 100,
        series: [
          { name: '幅值1', color: '#ff5f7a' },
          { name: '幅值2', color: '#ffc94a' },
          { name: '幅值3', color: '#9d7bff' },
        ],
      },
      timing: {
        unit: 'ms', decimals: 1, minRange: 5,
        series: [{ name: 'Δt', color: '#37d6ff' }],
      },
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
      }
      for (const p of ports) {
        const o = document.createElement('option');
        o.value = p.port;
        o.textContent = `${p.port} — ${p.description || '未知设备'}${p.bluetooth === 'yes' ? '（蓝牙）' : ''}`;
        sel.appendChild(o);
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
    const r = await this.api('api/connect', {
      port, baud, simulate,
      mode: $('#modeSel').value,
      intervalMs: parseInt($('#intRange').value, 10),
      trigger: $('#triggerSel').value,
    });
    btn.disabled = false;
    if (!r.ok) {
      this.showBanner(`连接失败：${r.error || '未知错误'}`, true);
      return;
    }
    this.resetData();
    this.connected = true;
    this.needAutoRead = true;
    this.setLinkPill(true, simulate ? '模拟器' : `${port} @ ${baud}`);
    this.showBanner(simulate
      ? '已连接模拟模组：它同时会说 UART 触发和 Modbus。'
      : `已连接 ${port}。若 2 秒内没有曲线，点「探测协议」或检查接线/波特率。`, false);
  },

  resetData() {
    this.t0 = null;
    this.latest = null;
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
      if (msg.type === 'batch') this.onSamples(msg.samples, msg.stats, msg.hint);
      else if (msg.type === 'state') this.onState(msg.state);
      else if (msg.type === 'idle') this.onStats(msg.stats);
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
    this.onSnapshot(state);
  },

  /* ---------------------------- 状态轮询 ---------------------------- */
  async pollState() {
    try {
      const s = await this.api('api/state');
      if (s && s.stats) this.onSnapshot(s);
    } catch (e) { /* 服务端刚起来时忽略 */ }
    clearTimeout(this.stateTimer);
    this.stateTimer = setTimeout(() => this.pollState(), 650);
  },

  onSnapshot(s) {
    const cfg = s.config || {};
    this.thresholdMm = cfg.thresholdMm || 0;

    // ---- 探测状态：只在变化时提示 ----
    const p = s.probe || {};
    const sig = `${p.status}|${p.protocol}|${p.at}`;
    if (sig !== this.lastProbeSignature) {
      this.lastProbeSignature = sig;
      if (p.status === 'done') {
        this.showBanner(`探测成功：${p.protocol === 'modbus' ? 'Modbus-RTU' : 'UART 触发'} — ${p.detail}`, false, 'ok');
      } else if (p.status === 'failed') {
        this.showBanner(`探测失败：${p.detail}`, true);
      } else if (p.status === 'running') {
        this.showBanner('正在探测协议…（先试 Modbus，再试 UART 触发）', false);
      }
    }
    if (p.status === 'done' || p.status === 'failed') {
      $('#parseHint').textContent = p.status === 'done'
        ? `已识别 ${p.protocol}` : '未识别到协议';
    }

    // ---- 最后一条 UART 帧 ----
    const u = s.lastUart;
    if (u) {
      $('#uartH0').textContent = '0xFF';      $('#uartH1').textContent = u.dataH.toString(16).toUpperCase().padStart(2, '0');
      $('#uartH2').textContent = u.dataL.toString(16).toUpperCase().padStart(2, '0');
      $('#uartH3').textContent = u.sum.toString(16).toUpperCase().padStart(2, '0');
      const ok = u.sum === u.sumCalc;
      $('#uartH3').parentElement.classList.toggle('bad', !ok);
      $('#uartNote').textContent = `距离 = ${u.dataH}×256 + ${u.dataL} = ${u.distanceMm} mm · `
        + `SUM 校验 ${ok ? '通过' : `失败（应为 0x${u.sumCalc.toString(16).toUpperCase()}）`}`;
    } else {
      for (const id of ['#uartH1', '#uartH2', '#uartH3']) {
        $(id).textContent = '—';
        $(id).parentElement.classList.remove('bad');
      }
      $('#uartNote').textContent = (s.stats && s.stats.mode === 'modbus')
        ? '当前是 Modbus 模式，总线上没有 UART 帧'
        : '还没收到 UART 帧（触发一下，或用「探测协议」）';
    }

    // ---- 最后一条 Modbus 响应 ----
    const r = s.lastResponse;
    if (r) {
      $('#modbusHex').textContent = r.hex || '—';
      const names = s.regNames || {};
      if (r.kind === 'read' && r.registers) {
        const reg = r.reg || 0;
        $('#modbusNote').textContent = r.registers.map((v, i) => {
          const addr = reg + i;
          const nm = names[String(addr)] || '';
          return `0x${addr.toString(16).toUpperCase().padStart(4, '0')} ${nm}=${v}`;
        }).join('  ');
      } else if (r.kind === 'write') {
        $('#modbusNote').textContent = `写寄存器回显，值 = 0x${(r.value || 0).toString(16).toUpperCase()}`;
      } else {
        $('#modbusNote').textContent = `异常响应，异常码 ${r.exception}`;
      }
    }

    // ---- 寄存器表 ----
    if (s.lastRegisters && s.lastRegisters.values && s.lastRegisters.values.length) {
      const names = s.regNames || {};
      const rows = s.lastRegisters.values.map((v, i) => {
        const addr = s.lastRegisters.reg + i;
        const nm = names[String(addr)] || '未知';
        return `<div class="rt"><span>0x${addr.toString(16).toUpperCase().padStart(4, '0')}</span>`
          + `<span>${nm}</span><b>${v} / 0x${v.toString(16).toUpperCase()}</b></div>`;
      });
      $('#regTable').innerHTML = rows.join('');
      $('#regHint').textContent = `0x${s.lastRegisters.reg.toString(16).toUpperCase().padStart(4, '0')} ×${s.lastRegisters.count}`;
    }

    // ---- 配置回填 ----
    this.syncConfigUi(s);
    this.maybeAutoRead(s);
  },

  /* 连上 Modbus 后自动读一次寄存器，让「Modbus 寄存器」面板不至于空着 */
  maybeAutoRead(s) {
    if (!this.needAutoRead) return;
    const st = s.stats || {};
    if (!st.connected) return;
    if (st.mode !== 'modbus') {
      if (st.mode === 'uart' || st.mode === 'listen') this.needAutoRead = false;
      return;
    }
    this.needAutoRead = false;
    this.api('api/command', { cmd: 'read', reg: 0x0101, count: 1 })
      .then(() => setTimeout(() => this.pollState(), 300))
      .catch(() => {});
  },

  syncConfigUi(s) {
    const cfg = s.config || {};
    const stats = s.stats || {};

    if (document.activeElement !== $('#modeSel') && stats.mode && MODE_NAMES[stats.mode]) {
      $('#modeSel').value = stats.mode;
    }
    if (s.profiles && !this.profilesReady) {
      const sel = $('#profileSel');
      sel.innerHTML = '';
      for (const [key, p] of Object.entries(s.profiles)) {
        const o = document.createElement('option');
        o.value = key;
        o.textContent = p.label;
        sel.appendChild(o);
      }
      this.profilesReady = true;
    }
    if (cfg.profile && document.activeElement !== $('#profileSel')) {
      $('#profileSel').value = cfg.profile;
    }
    const prof = s.profiles && s.profiles[cfg.profile];
    if (prof) {
      $('#profileHint').textContent = `下限 ${(prof.minPeriodUs / 1000).toFixed(0)}ms`;
    }
    if (stats.intervalMs && document.activeElement !== $('#intRange')) {
      const v = clamp(Math.round(stats.intervalMs), 20, 500);
      $('#intRange').value = v;
      $('#intOut').textContent = `${v} ms`;
    }
    if (stats.trigger && document.activeElement !== $('#triggerSel')) {
      $('#triggerSel').value = stats.trigger;
    }
    if (cfg.thresholdMm !== undefined && document.activeElement !== $('#thrRange')) {
      $('#thrRange').value = cfg.thresholdMm;
      $('#thrOut').textContent = cfg.thresholdMm > 0 ? `${cfg.thresholdMm} mm` : '关';
    }
    if (cfg.median !== undefined && document.activeElement !== $('#medianSel')) {
      $('#medianSel').value = String(cfg.median);
    }
    if (cfg.emaAlpha !== undefined && document.activeElement !== $('#emaSel')) {
      $('#emaSel').value = String(cfg.emaAlpha);
    }
    if (cfg.addr !== undefined && document.activeElement !== $('#addrIn')) {
      $('#addrIn').value = String(cfg.addr);
    }
    if (cfg.rangeMm !== undefined && document.activeElement !== $('#rangeIn')) {
      $('#rangeIn').value = String(cfg.rangeMm);
    }
    $('#cfgHint').textContent = `${MODE_NAMES[stats.mode] || stats.mode || '—'} · `
      + `${stats.intervalMs || 0}ms · 地址 0x${(cfg.addr || 1).toString(16).toUpperCase()}`;
  },

  /* ---------------------------- 采样 ---------------------------- */
  onSamples(samples, stats, hint) {
    if (hint === 'resync') this.resetData();
    if (!samples || !samples.length) { this.onStats(stats); return; }

    if (this.t0 === null) this.t0 = samples[0].t;
    const C = this.charts;

    for (const s of samples) {
      const t = (s.t - this.t0) / 1e6;
      // 回波/幅值为 0 表示「这一路没有回波」，画成断点而不是画到 0 ——
      // 否则第 3 回波时有时无，曲线会变成一片锯齿。
      const gap = (v) => (v > 0 ? v : NaN);
      // 距离为 0（无回波）/负值（模组报错）不是「距离 0mm」，画成断点；
      // 盲区和超量程是有意义的数，照画（盲区那正是「贴脸了」）。
      const distance = (s.v === 1 || s.v === 4) ? NaN : s.d;
      if (!this.pausedAll) {
        C.distance.push(t, [distance, s.f]);
        if (s.e) C.echo.push(t, [gap(s.e[0]), gap(s.e[1]), gap(s.e[2])]);
        else C.echo.push(t, [NaN, NaN, NaN]);
        if (s.a) C.amp.push(t, [gap(s.a[0]), gap(s.a[1]), gap(s.a[2])]);
        else C.amp.push(t, [NaN, NaN, NaN]);
        C.timing.push(t, [s.dt / 1000]);
      }
      this.latest = s;
      if (this.recording) this.recordRow(t, s);
    }

    C.distance.alarm = !!samples[samples.length - 1].alarm;
    this.onStats(stats);
  },

  onStats(st) {
    if (!st) return;
    const rate = st.rate || 0;
    $('#pillRate').textContent = `${rate.toFixed(1)} Hz`;

    const chk = st.uartChkErr || 0;
    const crc = st.modbusCrcErr || 0;
    const errEl = $('#pillErr');
    errEl.textContent = `错 ${chk} / ${crc}`;
    errEl.classList.toggle('bad', chk + crc > 0);

    $('#pillMode').textContent = MODE_NAMES[st.mode] || st.mode || '—';

    if (st.connected !== undefined) {
      const was = this.connected;
      this.connected = !!st.connected;
      if (this.connected && !was && st.link) this.setLinkPill(true, st.link.label);
      else if (!this.connected && was) this.setLinkPill(false);
    }

    // 统计面板
    $('#stRate').textContent = `${rate.toFixed(1)} Hz`;
    $('#stSamples').textContent = st.samples || 0;
    $('#stUart').textContent = st.uartFrames || 0;
    $('#stModbus').textContent = st.modbusResp || 0;
    $('#stChk').textContent = chk;
    $('#stCrc').textContent = crc;
    $('#stExc').textContent = st.modbusExc || 0;
    $('#stTimeout').textContent = st.modbusTimeout || 0;
    $('#stLatency').textContent = st.latencyUs ? `${(st.latencyUs / 1000).toFixed(1)} ms` : '—';
    $('#stDt').textContent = st.lastDtUs ? `${(st.lastDtUs / 1000).toFixed(1)} ms` : '—';
    $('#stInvalid').textContent = st.invalid || 0;
    $('#stBytes').textContent = `${st.bytesIn || 0} / ${st.bytesOut || 0}`;
    $('#stChk').classList.toggle('bad', chk > 0);
    $('#stCrc').classList.toggle('bad', crc > 0);
    $('#stTimeout').classList.toggle('bad', (st.modbusTimeout || 0) > 0);

    $('#linkText').textContent = st.link ? (st.link.label || '') : '未连接';
    if (st.error && st.error !== this._lastError) {
      this._lastError = st.error;
      this.showBanner(st.error, true, null, 12000);
    } else if (!st.error) {
      this._lastError = null;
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
    const big = $('#bigDist');
    big.textContent = String(s.d);
    big.className = '';
    if (s.v !== 0) big.classList.add(VALID_CLASS[s.v] || 'bad');
    if (s.alarm) big.classList.add('alarm');

    $('#bigUnit').textContent = 'mm';
    $('#distCm').textContent = `${fmt(s.cm, 1)} cm`;
    $('#distM').textContent = `${fmt(s.m, 3)} m`;
    $('#distSeq').textContent = `#${s.s} · ${s.src === 'uart' ? 'UART' : 'Modbus'}`;

    const validTxt = VALID_NAMES[s.v] || '?';
    $('#stateText').textContent = `${validTxt}${s.out ? ' · 跳变' : ''}${s.alarm ? ' · 报警' : ''}`;

    set('filtered', fmt(s.f, 0));
    set('min', s.mn);
    set('max', s.mx);
    set('avg', fmt(s.avg, 0));
    set('dt', `${fmt(s.dt / 1000, 1)} ms`);
    set('echoes', s.e ? s.e.join(' / ') : '—（切到「回波全套」）');
    set('amps', s.a ? s.a.join(' / ') : '—（切到「回波全套」）');

    // 报警胶囊
    const pa = $('#pillAlarm');
    if (this.thresholdMm > 0) {
      pa.classList.toggle('alarm', !!s.alarm);
      pa.innerHTML = s.alarm ? '<i class="dot"></i><b>报警：低于阈值</b>' : '<b>正常</b>';
    } else {
      pa.classList.remove('alarm');
      pa.innerHTML = '<b>阈值 关</b>';
    }
  },

  /* ---------------------------- 录制 ---------------------------- */
  recordRow(t, s) {
    const e = s.e || [NaN, NaN, NaN];
    const a = s.a || [NaN, NaN, NaN];
    this.recRows.push([
      t.toFixed(4), s.s, s.d, s.v, s.src,
      ...e.map(v => (Number.isFinite(v) ? v : '')),
      ...a.map(v => (Number.isFinite(v) ? v : '')),
      fmt(s.f, 1), s.mn, s.mx, (s.dt / 1000).toFixed(2),
    ]);
    if (this.recRows.length % 20 === 0) {
      $('#recHint').textContent = `录制中 ${this.recRows.length} 行`;
    }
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
    const head = '# DYP-L08 录制 — t 是相对第一帧的秒数；d_mm 为原始距离；v: 0有效 1无回波 2盲区 3超量程 4非法；f_mm 为滤波后\n'
      + 't,seq,d_mm,valid,src,echo1_mm,echo2_mm,echo3_mm,amp1_mv,amp2_mv,amp3_mv,f_mm,win_min,win_max,dt_ms\n';
    const body = this.recRows.map(r => r.join(',')).join('\n');
    const blob = new Blob([head + body], { type: 'text/csv;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `dyp_l08_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.csv`;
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
      const r = await this.api(`api/raw?cursor=${this.rawCursor}&limit=120`);
      this.rawCursor = r.cursor;
      for (const f of r.frames) {
        const arrow = f.dir === 'tx' ? '→' : '←';
        this.rawLines.push(
          `<span class="idx">${String(f.n).padStart(6, ' ')}</span> `
          + `<span class="${f.dir === 'tx' ? 'tx' : 'rx'}">${arrow}</span> `
          + `<span class="${f.kind}">${f.hex || '(空)'}</span> `
          + `<span class="idx">${f.note || ''}</span>`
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
  showBanner(text, isErr, kind, ms) {
    const b = $('#banner');
    b.textContent = text;
    b.classList.remove('hidden');
    b.classList.toggle('err', !!isErr);
    b.classList.toggle('ok', kind === 'ok');
    clearTimeout(this.bannerTimer);
    this.bannerTimer = setTimeout(() => b.classList.add('hidden'), ms || (isErr ? 9000 : 4000));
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

    // ---- 探测 ----
    $('#probeBtn').addEventListener('click', async () => {
      const r = await this.api('api/probe', {});
      if (!r.ok) this.showBanner(`探测失败：${r.error || '未连接'}`, true);
      else this.showBanner('开始探测：先试 Modbus，再试 UART 触发…', false);
    });

    // ---- 采集设置 ----
    $('#modeSel').addEventListener('change', (e) => {
      this.api('api/config', { mode: e.target.value });
      this.showBanner(`模式切到「${e.target.selectedOptions[0].textContent}」`, false);
    });
    $('#profileSel').addEventListener('change', (e) => {
      this.api('api/config', { profile: e.target.value });
    });
    let intTimer = null;
    $('#intRange').addEventListener('input', (e) => {
      const v = parseInt(e.target.value, 10);
      $('#intOut').textContent = `${v} ms`;
      clearTimeout(intTimer);
      intTimer = setTimeout(() => this.api('api/config', { intervalMs: v }), 120);
    });
    $('#triggerSel').addEventListener('change', (e) => {
      this.api('api/config', { trigger: e.target.value });
    });

    let thrTimer = null;
    $('#thrRange').addEventListener('input', (e) => {
      const v = parseInt(e.target.value, 10);
      this.thresholdMm = v;
      $('#thrOut').textContent = v > 0 ? `${v} mm` : '关';
      clearTimeout(thrTimer);
      thrTimer = setTimeout(() => this.api('api/config', { thresholdMm: v }), 120);
    });

    $('#medianSel').addEventListener('change', (e) => {
      this.api('api/config', { median: parseInt(e.target.value, 10) });
    });
    $('#emaSel').addEventListener('change', (e) => {
      this.api('api/config', { emaAlpha: parseFloat(e.target.value) });
    });
    $('#writePreset').addEventListener('change', (e) => {
      const defaults = {
        '0x0208': '4', '0x0207': '0', '0x021F': '10000',
        '0x0200': '1', '0x0201': '9', '0x023C': '1',
      };
      $('#writeValue').value = defaults[e.target.value] || '0';
    });

    $('#addrIn').addEventListener('change', (e) => {
      const addr = clamp(parseNum(e.target.value, 1), 1, 254);
      e.target.value = String(addr);
      this.api('api/config', { addr });
      this.showBanner(`从机地址改为 ${addr}（只影响本页请求，不改模组）`, false);
    });
    $('#rangeIn').addEventListener('change', (e) => {
      const rangeMm = clamp(parseNum(e.target.value, 10000), 300, 15000);
      e.target.value = String(rangeMm);
      this.api('api/config', { rangeMm });
    });

    // ---- 寄存器读 ----
    $('#regRead').addEventListener('click', async () => {
      const reg = parseNum($('#regAddr').value, 0x0101);
      const count = clamp(parseNum($('#regCount').value, 1), 1, 16);
      const r = await this.api('api/command', { cmd: 'read', reg, count });
      if (!r.ok) this.showBanner(`读寄存器失败：${r.error || '未连接'}`, true);
      else setTimeout(() => this.pollState(), 300);
    });

    // ---- 寄存器写 ----
    $('#writeBtn').addEventListener('click', async () => {
      const reg = parseNum($('#writePreset').value, 0);
      const value = parseNum($('#writeValue').value, 0);
      if (reg === 0x0200 || reg === 0x0201) {
        const what = reg === 0x0200 ? '从机地址' : '波特率';
        if (!confirm(`要修改${what}（寄存器 0x${reg.toString(16).toUpperCase()} = ${value}）吗？\n`
          + '改完当前链路可能立即失效，需要重新连接。')) return;
      }
      const r = await this.api('api/command', { cmd: 'write', reg, value });
      if (!r.ok) this.showBanner(`写寄存器失败：${r.error || '未连接'}`, true);
      else {
        this.showBanner(r.note || `已下发写 0x${reg.toString(16).toUpperCase()} = ${value}`, false);
        $('#writeHint').textContent = r.note || `已下发：0x${reg.toString(16).toUpperCase()} = ${value}`;
        setTimeout(() => this.pollState(), 300);
      }
    });

    // ---- 统计 / 原始帧 / 录制 ----
    $('#resetStats').addEventListener('click', () => this.api('api/command', { cmd: 'reset_stats' }));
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
