/* ==========================================================================
   WT-DP03 水深水压调试台 —— 前端逻辑
   --------------------------------------------------------------------------
   本文件只做「展示」。协议解析、单位换算、相对深度、指令编解码全部在
   服务端的 wt_dp03_protocol.py 里完成，前端拿到的已经是 °C / kPa / m。
   ========================================================================== */
(() => {
'use strict';

const $  = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const fmt = (v, d = 1) => (Number.isFinite(v) ? v.toFixed(d) : '—');
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
const esc = (s) => String(s == null ? '' : s)
  .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

const RESP_LABEL = {
  OK: '测试通过', CFG: '进入配置模式', EXIT: '退出配置模式',
  INIT: '校准完成', RESET: '已重启', RRATE: '输出周期', KFILT: 'K 值滤波',
};

/* ======================================================================
   1. 滚动示波器（Canvas / 自动量程 / 悬停读数 / 高密度降采样）
   ====================================================================== */
class Chart {
  constructor(root, cfg) {
    this.root = root;
    this.cfg = Object.assign({
      series: [{ name: 'v', color: '#4aa8ff' }],
      unit: '',
      minRange: 1,
      decimals: 1,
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
    if (btn) {
      btn.textContent = f ? '继续' : '暂停';
      btn.classList.toggle('on', f);
    }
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
      this.vnow.textContent = this.cols.map((c, i) => {
        const v = c[c.length - 1];
        return `${this.cfg.series[i].name} ${Number.isFinite(v) ? v.toFixed(this.cfg.decimals) : '—'}`;
      }).join('  ');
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

    const padL = 54, padR = 10, padT = 8, padB = 17;
    const pw = Math.max(1, w - padL - padR);
    const ph = Math.max(1, h - padT - padB);

    const tEnd = this.frozen ? this.frozenT : this.lastT;
    const tStart = tEnd - this.window;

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

    const half = Math.max((hi - lo) / 2, this.cfg.minRange / 2);
    const mid = (hi + lo) / 2;
    const tLo = mid - half, tHi = mid + half;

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
  const v = /^0x/i.test(s) ? parseInt(s, 16) : parseFloat(s);
  return Number.isFinite(v) ? v : fallback;
}

function hhmmss(sec) {
  if (!Number.isFinite(sec) || sec < 0) return '—';
  const s = Math.floor(sec % 60);
  const m = Math.floor(sec / 60) % 60;
  const h = Math.floor(sec / 3600);
  return `${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

/* ======================================================================
   3. 应用主体
   ====================================================================== */
const App = {
  es: null,
  connected: false,
  t0: null,
  latest: null,
  configMode: false,
  pausedAll: false,
  charts: {},
  rawOn: false,
  rawCursor: 0,
  rawLines: [],
  recording: false,
  recRows: [],
  lastUiUpdate: 0,
  bannerTimer: null,
  stateTimer: null,
  lastRespSig: '',
  respLines: [],
  espBridge: false,
  zeroKpa: null,
  autoZero: true,

  init() {
    this.pageOpenedAt = Date.now() / 1000;
    this.buildCharts();
    this.bindUi();
    this.refreshPorts();
    this.connectStream();
    this.pollState();
    requestAnimationFrame(() => this.loop());
  },

  buildCharts() {
    const defs = {
      depth: {
        unit: 'm', decimals: 3, minRange: 0.6,
        series: [
          { name: 'Deep', color: '#4aa8ff' },
          { name: '相对', color: '#2ee6a8' },
        ],
      },
      pressure: {
        unit: 'kPa', decimals: 2, minRange: 2,
        series: [{ name: '绝压', color: '#37d6ff' }],
      },
      temp: {
        unit: '°C', decimals: 2, minRange: 1,
        series: [{ name: '水温', color: '#ffc94a' }],
      },
      timing: {
        unit: 'ms', decimals: 1, minRange: 20,
        series: [{ name: 'Δt', color: '#9d7bff' }],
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

  /* ----------------------------- HTTP ----------------------------- */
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
        sel.innerHTML = '<option value="">（无串口，可勾选「模拟」）</option>';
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
    const r = await this.api('api/connect', { port, baud, simulate });
    btn.disabled = false;
    if (!r.ok) {
      this.showBanner(`连接失败：${r.error || '未知错误'}`, true);
      return;
    }
    this.resetData();
    this.connected = true;
    this.setBridgeMode(r.link);
    $('#simChk').checked = simulate;
    this.setLinkPill(true, simulate ? '模拟器' : `${port} @ ${baud}`);
    this.showBanner(simulate
      ? '已连接模拟器：它会按深度-压力关系生成数据，并应答 AT 指令。'
      : this.espBridge ? `已连接 ${port}（ESP32 I²C 桥接）。`
        : `已连接 ${port}。若没有曲线，请检查 UART 接线和波特率。`,
    false);
    setTimeout(() => this.pollState(), 300);
    if (!simulate && !this.espBridge) {
      setTimeout(() => this.probeSettings(), 600);
      setTimeout(() => this.recoverIfSilent(), 4500);
    }
  },

  resetData() {
    this.t0 = null;
    this.latest = null;
    for (const c of Object.values(this.charts)) c.reset();
  },

  setBridgeMode(link) {
    this.espBridge = Boolean(link?.espBridge);
    $('#uartCommands').hidden = this.espBridge;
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

  /** 服务端用 --port 直连时，下拉框默认停在列表第一项（常是蓝牙口），这里对齐真实端口 */
  syncPortSelect(port) {
    if (!port) return;
    const sel = $('#portSel');
    if (sel.value === port) return;
    let opt = Array.from(sel.options).find((o) => o.value === port);
    if (!opt) {
      const only = sel.options.length === 1 && sel.options[0].value === '';
      if (only) sel.removeChild(sel.options[0]);
      opt = document.createElement('option');
      opt.value = port;
      opt.textContent = `${port}（当前连接）`;
      sel.appendChild(opt);
    }
    sel.value = port;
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
      else if (msg.type === 'state') this.onSnapshot(msg.state);
      else if (msg.type === 'idle') this.onStats(msg.stats);
    };
    es.onerror = () => {
      this.setLinkPill(false);
      this.showBanner('与调试服务断开了，正在重连…（服务端还在跑的话会自动恢复）', true);
    };
    es.onopen = () => { $('#banner').classList.add('hidden'); };
  },

  /* --------------------------- 状态轮询 --------------------------- */
  async pollState() {
    try {
      const s = await this.api('api/state');
      if (s && s.stats) this.onSnapshot(s);
    } catch (e) { /* 服务端刚起来时忽略 */ }
    clearTimeout(this.stateTimer);
    this.stateTimer = setTimeout(() => this.pollState(), 700);
  },

  onSnapshot(s) {
    this.onStats(s.stats || {});
    const cfg = s.config || {};
    this.zeroKpa = cfg.zeroKpa;

    if (document.activeElement !== $('#densitySel') && cfg.density) {
      $('#densitySel').value = String(cfg.density);
    }
    if (document.activeElement !== $('#autoZeroChk') && cfg.autoZero !== undefined) {
      $('#autoZeroChk').checked = !!cfg.autoZero;
    }
    $('#cfgHint').textContent = cfg.configMode ? '配置模式（数据暂停）' : '正常输出';
    $('#zeroVal').textContent = Number.isFinite(cfg.zeroKpa) ? fmt(cfg.zeroKpa, 2) : '—';
    $('#stUptime').textContent = hhmmss(s.uptime);

    const r = s.lastResponse;
    if (r) {
      const sig = `${r.text}|${r.t}`;
      if (sig !== this.lastRespSig) {
        this.lastRespSig = sig;
        // 页面刚打开时 /api/state 会带回上一条响应，别把它当成「刚发生」
        const fresh = !r.at || r.at >= this.pageOpenedAt - 1.0;
        if (fresh) this.appendResponse(r);
      }
    }
    if (s.lastFrame) {
      $('#lastLine').textContent = s.lastFrame.line || '—';
      if (!this.latest) this.updateReadout(s.lastFrame);
    }
    // 进入/退出配置模式时提示一次
    const cm = !!(s.stats && s.stats.configMode);
    if (cm !== this.configMode) {
      this.configMode = cm;
      if (cm) this.showBanner('已进入配置模式：传感器暂停刷数据，记得点「退出配置」。', false);
    }
  },

  onStats(st) {
    if (!st) return;
    const rate = st.rate || 0;
    $('#pillRate').textContent = `${rate.toFixed(1)} Hz`;

    const errs = (st.partial || 0) + (st.invalid || 0);
    const ovf = st.overflow || 0;
    const errEl = $('#pillErr');
    errEl.textContent = `错 ${errs} / ${ovf}`;
    errEl.classList.toggle('bad', errs + ovf > 0);

    const modeEl = $('#pillMode');
    if (st.configMode) {
      modeEl.textContent = '配置模式';
      modeEl.classList.add('warn');
    } else {
      modeEl.textContent = '正常输出';
      modeEl.classList.remove('warn');
    }

    if (st.connected !== undefined) {
      const was = this.connected;
      this.connected = !!st.connected;
      this.setBridgeMode(this.connected ? st.link : null);
      if (this.connected && !was && st.link) {
        this.setLinkPill(true, st.link.label);
        if (!st.simulate && !this.espBridge) {
          this.probeSettings();                                   // 新连接：读一次设备真实设置
          setTimeout(() => this.recoverIfSilent(), 4500);          // 没数据就补 AT+EXIT
        }
      } else if (!this.connected && was) this.setLinkPill(false);
    }
    if (st.connected && st.link && st.link.port) this.syncPortSelect(st.link.port);
    // 模拟器的周期会被 AT+RRATE 改掉，顶栏标签跟着 /api/state 更新
    if (st.connected && st.simulate && st.link && st.link.label) {
      $('#pillLink b').textContent = st.link.label;
    }

    $('#stRate').textContent = `${rate.toFixed(1)} Hz`;
    $('#stFrames').textContent = st.frames || 0;
    $('#stLines').textContent = st.lines || 0;
    $('#stResponses').textContent = st.responses || 0;
    $('#stPartial').textContent = st.partial || 0;
    $('#stInvalid').textContent = st.invalid || 0;
    $('#stOverflow').textContent = ovf;
    $('#stDt').textContent = st.lastDtUs ? `${(st.lastDtUs / 1000).toFixed(1)} ms` : '—';
    $('#stBytes').textContent = `${st.bytesIn || 0} / ${st.bytesOut || 0}`;
    $('#stPartial').classList.toggle('bad', (st.partial || 0) > 0);
    $('#stInvalid').classList.toggle('bad', (st.invalid || 0) > 0);
    $('#stOverflow').classList.toggle('bad', ovf > 0);

    $('#linkText').textContent = st.link ? (st.link.label || '') : '未连接';
    if (st.error && st.error !== this._lastError) {
      this._lastError = st.error;
      this.showBanner(st.error, true, null, 12000);
    } else if (!st.error) {
      this._lastError = null;
    }
  },

  appendResponse(r) {
    const t = r.at ? new Date(r.at * 1000) : new Date();
    const hh = `${String(t.getHours()).padStart(2, '0')}:${String(t.getMinutes()).padStart(2, '0')}:${String(t.getSeconds()).padStart(2, '0')}`;
    let line = `[${hh}] ${esc(r.text)}`;
    const label = RESP_LABEL[r.name];
    if (label) line += `   → ${label}`;
    this.respLines.push(line);
    if (this.respLines.length > 10) this.respLines.shift();
    $('#respLog').innerHTML = this.respLines.join('\n');
    $('#respLog').scrollTop = $('#respLog').scrollHeight;
  },

  /* ---------------------------- 采样 ---------------------------- */
  onSamples(samples, stats, hint) {
    if (hint === 'resync') this.resetData();
    if (!samples || !samples.length) { this.onStats(stats); return; }

    if (this.t0 === null) this.t0 = samples[0].t;
    const C = this.charts;

    for (const s of samples) {
      const t = (s.t - this.t0) / 1e6;
      // rel 为 null（未启用相对深度）时画断点，不要画到 0
      const rel = Number.isFinite(s.rel) ? s.rel : NaN;
      // 进出配置模式会停发十几秒，那一帧的 Δt 是「断流时长」而不是采样间隔。
      // 画成断点，否则自动量程会被一个 30s 的尖峰撑爆，正常 50ms 波动被压平。
      const dtMs = s.dt / 1000;
      const dtPlot = (dtMs > 0 && dtMs <= 5000) ? dtMs : NaN;
      if (!this.pausedAll) {
        C.depth.push(t, [s.d, rel]);
        C.pressure.push(t, [s.p]);
        C.temp.push(t, [s.tc]);
        C.timing.push(t, [dtPlot]);
      }
      this.latest = s;
      if (this.recording) this.recordRow(t, s);
      this.checkCalibration(s);
    }
    this.onStats(stats);
  },

  /* ---------------------------- 渲染循环 ---------------------------- */
  loop() {
    const now = performance.now();
    for (const c of Object.values(this.charts)) c.draw();

    if (this.latest && now - this.lastUiUpdate > 100) {
      this.lastUiUpdate = now;
      this.updateReadout(this.latest);
    }
    requestAnimationFrame(() => this.loop());
  },

  updateReadout(s) {
    const big = $('#bigDepth');
    big.textContent = fmt(s.d, 3);
    big.className = (Number.isFinite(s.d) && s.d < -0.05) ? 'warn' : '';

    $('#bigUnit').textContent = 'm';
    $('#relDepth').textContent = Number.isFinite(s.rel)
      ? `相对深度 ${fmt(s.rel, 3)} m`
      : '相对深度 —';
    $('#seqVal').textContent = `#${s.s || '—'}`;

    $('#pressureVal').textContent = fmt(s.p, 2);
    $('#tempVal').textContent = fmt(s.tc, 2);
    $('#dtVal').textContent = s.dt
      ? fmt(s.dt / 1000, s.dt >= 100000 ? 0 : 1) : '—';
    $('#stateText').textContent = this.configMode ? '配置模式' : '实时';
  },

  /* ---------------------------- 下发指令 ---------------------------- */
  async sendCmd(cmd, value, needsCfg) {
    if (!this.connected) {
      this.showBanner('未连接，先连上串口（或勾选「模拟」）。', true);
      return;
    }
    if (needsCfg && $('#autoCfgChk').checked && !this.configMode) {
      const r = await this.api('api/command', { cmd: 'cfg' });
      if (r.ok) {
        this.configMode = true;
        await sleep(180);
      }
    }
    const r = await this.api('api/command', { cmd, value });
    if (!r.ok) {
      this.showBanner(`指令失败：${r.error || '未知错误'}`, true);
      return;
    }
    this.showBanner(`已下发 ${r.tx}`, false, 'ok', 2600);
    setTimeout(() => this.pollState(), 260);
  },

  /** 发一条问询并等它新鲜的回包；返回数值或 null（超时/不匹配都算 null） */
  async _querySetting(cmd, names, ok) {
    let before = -1;
    try {
      const st0 = await this.api('api/state');
      if (st0 && st0.lastResponse) before = st0.lastResponse.t;
    } catch (e) { return null; }
    const r0 = await this.api('api/command', { cmd });
    if (!r0.ok) return null;
    for (let i = 0; i < 8; i++) {
      await sleep(130);
      let st;
      try { st = await this.api('api/state'); } catch (e) { continue; }
      const r = st && st.lastResponse;
      if (!r || r.t === before) continue;
      if (!names.includes(r.name)) continue;
      if (typeof r.value !== 'number' || !ok(r.value)) continue;
      return r.value;
    }
    return null;
  },

  /**
   * 连接后读一次传感器里的真实设置，回填输入框。
   * 问题是问询必须在配置模式，所以临时 AT+CFG，读完 AT+EXIT（不打断手动配置模式）。
   */
  async probeSettings() {
    if (!this.connected || this.probing || this.espBridge) return;
    // 读设置要先 AT+CFG（会暂停刷数据），关掉「自动进配置」就别自作主张
    if (!$('#autoCfgChk').checked) return;
    this.probing = true;
    const already = !!this.configMode;   // 用户自己已经在配置模式，就别替他退出
    try {
      if (!already) {
        await this.api('api/command', { cmd: 'cfg' });
        await sleep(200);
      }

      const rate = await this._querySetting('rrate_get', ['RRATE'],
        (v) => v >= 10 && v <= 60000);
      if (rate !== null) $('#rateInput').value = String(Math.round(rate));

      // 固件已知笔误：AT+KFILT? 可能回成 +RRATE=0.00，两种写法都收
      const k = await this._querySetting('kfilt_get', ['KFILT', 'RRATE'],
        (v) => v >= 0 && v <= 1.001);
      if (k !== null) $('#kfiltInput').value = k.toFixed(2);

      if (rate !== null || k !== null) {
        this.showBanner('已读取设备当前设置：输出周期 / K 值滤波已回填。', false, 'ok', 3200);
      }
    } catch (e) {
      /* 读不到就保持默认值，不影响数据 */
    } finally {
      // 成功、失败、还是中途被页面刷新/断开打断，都不能把传感器留在配置模式
      if (!already) {
        try { await this.api('api/command', { cmd: 'exit' }); } catch (e) { /* 已断开 */ }
        this.configMode = false;
      }
      this.probing = false;
      setTimeout(() => this.pollState(), 200);
    }
  },

  /** 连上后一直没数据：多半是上次被打断、传感器还停在配置模式，补一发 AT+EXIT */
  async recoverIfSilent() {
    if (this.espBridge) return;
    if (!this.connected) return;
    if (this.probing) {
      setTimeout(() => this.recoverIfSilent(), 1200);
      return;
    }
    if (this.latest) return;      // 已经有帧了，不用管

    const r = await this.api('api/command', { cmd: 'exit' });
    if (r && r.ok) {
      this.configMode = false;
      this.showBanner('连上后没有数据，已自动发送 AT+EXIT（传感器可能停在配置模式）。',
        false, 'ok', 6000);
    }
  },

  /**
   * 模块上电时若没读到 PROM 校准系数，会一直吐 20.000°C / 0.00000 kPa，
   * 表面看着「在正常工作、只是深度为 0」，很容易误判成坏了或接线问题。
   */
  checkCalibration(s) {
    const stuck = Math.abs(s.p) < 0.0005 && Math.abs(s.tc - 20) < 0.0005;
    if (stuck && !this.calWarned) {
      this.calWarned = true;
      this.showBanner('⚠ 传感器校准未加载（恒为 20.000°C / 0.00000 kPa）：'
        + '把 USB 拔下等 5 秒再插回，AT+RESET 不够。', true, null, 20000);
    } else if (!stuck) {
      this.calWarned = false;
    }
  },

  /* --------------------------- 原始数据 --------------------------- */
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
        const arrow = f.dir === 'tx' ? '→' : '←';
        const text = esc(f.text || '');
        const cls = f.dir === 'tx' ? 'tx'
          : (f.kind === 'invalid' || f.kind === 'empty') ? 'bad'
          : f.kind === 'response' ? 'ok' : 'rx';
        this.rawLines.push(
          `<span class="idx">${String(f.n).padStart(6, ' ')}</span> `
          + `<span class="${f.dir === 'tx' ? 'tx' : 'rx'}">${arrow}</span> `
          + `<span class="${cls}">${text || '(空行)'}</span> `
          + `<span class="idx">${esc(f.note || '')}</span>`
        );
      }
      if (this.rawLines.length > 300) this.rawLines.splice(0, this.rawLines.length - 300);
      const box = $('#rawLog');
      const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 24;
      box.innerHTML = this.rawLines.join('\n');
      if (atBottom) box.scrollTop = box.scrollHeight;
    } catch (e) { /* 忽略 */ }
    setTimeout(() => this.pollRaw(), 250);
  },

  /* ---------------------------- 录制 ---------------------------- */
  recordRow(t, s) {
    this.recRows.push([
      t.toFixed(4), s.s, fmt(s.tc, 3), fmt(s.p, 5), fmt(s.d, 3),
      Number.isFinite(s.rel) ? fmt(s.rel, 4) : '',
      s.dt ? (s.dt / 1000).toFixed(2) : '',
      `"${String(s.line || '').replace(/"/g, '""')}"`,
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
    const head = '# WT-DP03 录制 — t 是相对第一帧的秒数；rel_m 为按本页水密度换算的相对深度\n'
      + 't_s,seq,temp_c,pressure_kpa,depth_m,rel_m,dt_ms,raw_line\n';
    const body = this.recRows.map(r => r.join(',')).join('\n');
    const blob = new Blob([head + body], { type: 'text/csv;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `wt_dp03_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.csv`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  },

  /* ---------------------------- 横幅 ---------------------------- */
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
      this.resetData();
      this.recRows = [];
    });

    $('#windowSel').addEventListener('change', (e) => {
      // 只改时间窗，不清数据：切窗口不该把已经看到的曲线抹掉
      const w = parseFloat(e.target.value);
      for (const c of Object.values(this.charts)) c.setWindow(w);
    });

    // ---- 指令台 ----
    $$('[data-cmd]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const cmd = btn.dataset.cmd;
        const needsCfg = cmd === 'init' || cmd === 'reset';
        this.sendCmd(cmd, null, needsCfg);
      });
    });

    $('#rateGet').addEventListener('click', () => this.sendCmd('rrate_get', null, true));
    $('#rateSet').addEventListener('click', () => {
      const ms = clamp(Math.round(parseNum($('#rateInput').value, 1000)), 10, 60000);
      $('#rateInput').value = String(ms);
      this.sendCmd('rrate_set', ms, true);
    });
    $('#kfiltGet').addEventListener('click', () => this.sendCmd('kfilt_get', null, true));
    $('#kfiltSet').addEventListener('click', () => {
      const k = clamp(parseNum($('#kfiltInput').value, 0.02), 0, 1);
      $('#kfiltInput').value = k.toFixed(2);
      this.sendCmd('kfilt_set', k, true);
    });
    $('#rawSend').addEventListener('click', () => {
      const text = $('#cmdInput').value.trim();
      if (!text) return;
      this.sendCmd('raw', text, !/^AT$/i.test(text));
    });
    $('#cmdInput').addEventListener('keydown', (e) => {
      if (e.key === 'Enter') $('#rawSend').click();
    });

    // ---- 换算设置 ----
    $('#densitySel').addEventListener('change', async (e) => {
      const r = await this.api('api/config', { density: parseNum(e.target.value, 1025) });
      if (r.ok) {
        this.resetData();
        this.showBanner(`水密度改为 ${e.target.value} kg/m³，相对深度已按新密度重算。`, false);
      }
    });
    $('#autoZeroChk').addEventListener('change', (e) => {
      this.api('api/config', { autoZero: e.target.checked });
      this.showBanner(e.target.checked
        ? '已启用：连接后第一帧作为水面零点。'
        : '已关闭自动零点：相对深度需要手动「设为 0 m」。', false);
    });
    $('#zeroBtn').addEventListener('click', async () => {
      const r = await this.api('api/config', { zero: true });
      if (!r.ok) {
        this.showBanner(`设零点失败：${r.error || '未知错误'}`, true);
        return;
      }
      this.resetData();
      this.showBanner('已把当前压力记为 0 m 水面零点。', false, 'ok');
    });

    // ---- 统计 / 原始 / 录制 ----
    $('#resetStats').addEventListener('click', () => this.api('api/reset', {}));
    $('#rawToggle').addEventListener('click', () => this.toggleRaw());
    $('#recBtn').addEventListener('click', () => this.toggleRecord());
    $('#dlBtn').addEventListener('click', () => this.downloadCsv());

    document.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
      if (e.code === 'Space') { e.preventDefault(); $('#pauseAll').click(); }
    });
  },
};

document.addEventListener('DOMContentLoaded', () => App.init());
window.App = App;
})();
