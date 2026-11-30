(() => {
  "use strict";
  const { links, motorIds } = globalThis.ROVProtocol;
  const motorLabels = { M1: "左舷水平 · GPIO 39 / 40", M2: "垂直 · GPIO 41 / 42", M4: "右舷水平 · GPIO 7 / 6" };

  const views = {
    links: { label: "总览", title: "总览操作台", description: "选择通信链路，连接水下机器人。" },
    vehicle: { label: "水下视图", title: "水下姿态视图", description: "观察车头和车身的倾斜方向，对照姿态、水深与目标距离。" },
    motors: { label: "推进器", title: "推进器测试", description: "单独调试三台推进器，或发送整机方向和混控指令。" },
    all: { label: "综合遥测", title: "综合遥测", description: "同时读取姿态、水压、水温、深度和超声距离，查看实际样本率与每包字节数。" },
    imu: { label: "IMU", title: "IMU 测试", description: "查看姿态、加速度、角速度、磁场原始值和四元数。" },
    depth: { label: "水深", title: "水深测试", description: "读取水压和温度，在水面归零后测量相对深度。" },
    range: { label: "超声波", title: "超声波测试", description: "用水下已知距离的目标核对 DYP-L08 读数。" },
    comms: { label: "通信管理", title: "通信管理", description: "管理两条串口链路，检查固件应答与主板控制权。" },
  };
  const colors = ["#087d7d", "#5466c5", "#b56324"];
  const telemetry = {
    imu: {
      sensor: "IMU", chart: "姿态趋势", unit: "rad",
      metrics: [["横滚 Roll", "rad", 13], ["俯仰 Pitch", "rad", 14], ["航向 Yaw", "rad", 15], ["加速度模长", "m/s²", "norm"]],
      traces: [{ label: "Roll", index: 0 }, { label: "Pitch", index: 1 }, { label: "Yaw", index: 2 }],
      groups: [
        ["加速度 (m/s²)", ["X", "Y", "Z"], [0, 1, 2]],
        ["角速度 (rad/s)", ["X", "Y", "Z"], [3, 4, 5]],
        ["磁场 (原始计数)", ["X", "Y", "Z"], [6, 7, 8]],
        ["四元数", ["W", "X", "Y", "Z"], [9, 10, 11, 12]],
      ],
    },
    depth: {
      sensor: "DEPTH", chart: "深度趋势", unit: "m",
      metrics: [["相对深度", "m", 2], ["绝对压力", "kPa", 0], ["探头温度", "°C", 1], ["水面参考压力", "kPa", "surface"]],
      traces: [{ label: "水深", index: 2 }],
    },
    range: {
      sensor: "RANGE", chart: "距离趋势", unit: "mm",
      metrics: [["目标距离", "mm", 0], ["换算距离", "m", "meters"]],
      traces: [{ label: "超声距离", index: 0 }],
    },
  };

  const status = (id, text) => `<span class="status-tag" id="${id}">${text}</span>`;
  const command = (label, value, style = "") => (
    `<button class="button ${style}" type="button" data-command="${value}">${label}</button>`
  );
  const metric = ([label, unit, index]) => `
    <div class="metric">
      <div class="metric-label">${label}</div>
      <div class="metric-reading"><span data-value="${index}">—</span> <span class="unit">${unit}</span></div>
      ${index === 2 && unit === "m" ? '<div class="subtle" id="depth-reference">等待样本</div>' : ""}
    </div>`;

  function linkPanel() {
    return `
      <section class="panel link-panel">
        <div class="panel-heading"><h2>设备连接</h2></div>
        <div class="link-list">${Object.entries(links).map(([id, link]) => `
          <div class="link-row">
            <span class="link-icon ${id.toLowerCase()}" aria-hidden="true"></span>
            <div class="link-details">
              <strong>${link.label}</strong><span class="link-type">${id === "RS485" ? "有线串口" : "无线电台"}</span>
            </div>
            ${status(`link-${id}`, "未连接")}
            <span class="link-spec">${link.baud} baud <b>·</b> 8N1</span>
            <button class="button primary" type="button" data-port="${id}" aria-label="连接 ${link.label}">选择串口</button>
          </div>`).join("")}
        </div>
        <p class="field-hint" id="serial-hint"></p>
      </section>`;
  }

  function diagnosticsPanel() {
    return `
      <section class="panel">
        <div class="panel-heading"><h2>固件指令</h2></div>
        <div class="button-row">
          ${command("握手", "HELLO", "primary")}
          ${command("PING", "PING", "outline")}
          ${command("查询状态", "STATUS", "outline")}
          ${command("查询控制权", "LINK", "outline")}
          ${command("整机停车", "MOVE,STOP", "stop")}
          ${command("急停复位", "RESET", "outline")}
        </div>
      </section>
      <section class="panel">
        <div class="panel-heading"><h2>双链路仲裁</h2><button type="button" class="button outline" id="arbitration">运行测试</button></div>
        <p class="field-hint">两条链路接到同一主板，停车后验证 RS485 占用、LoRa 被拦截和停车后接管。</p>
        <ol class="checks" aria-label="仲裁测试结果">
          <li><span>固件处于停车且控制权为空</span>${status("arb-ready", "待测")}</li>
          <li><span>RS485 取得控制权</span>${status("arb-owner", "待测")}</li>
          <li><span>LoRa 收到 ERR,BUSY</span>${status("arb-blocked", "待测")}</li>
          <li><span>LoRa 停车并接管</span>${status("arb-switch", "待测")}</li>
        </ol>
      </section>`;
  }

  function motorPanel() {
    return `
      <section class="panel">
        <div class="panel-heading"><h2>单台推进器</h2>${command("刷新状态", "STATUS", "outline")}</div>
        <div class="motor-list">${motorIds.map((id) => `
            <div class="motor-card" data-motor="${id}">
              <div class="motor-header">
                <div><strong>${id}</strong><span class="subtle">${motorLabels[id]}</span></div>
                ${status(`state-${id}`, "未查询")}
              </div>
              <div class="motor-inputs">
                <label class="field">占空比
                  <input id="duty-${id}" type="number" min="0" max="255" step="1" value="40" aria-label="${id} 占空比">
                </label>
                <label class="field">逻辑方向
                  <select id="dir-${id}" aria-label="${id} 方向"><option value="F">F</option><option value="R">R</option></select>
                </label>
                <p class="reported" id="reported-${id}">主板回报 · —</p>
              </div>
              <div class="button-row">
                <button type="button" class="button primary" data-motor-action="start">启动</button>
                <button type="button" class="button outline" data-motor-action="duty">设速度</button>
                <button type="button" class="button outline" data-motor-action="dir">设方向</button>
                <button type="button" class="button stop" data-motor-action="off">停止</button>
              </div>
            </div>`).join("")}</div>
        <p class="field-hint">更改正在运行的推进器方向时，固件会先停该台推进器。</p>
      </section>
      <section class="panel">
        <div class="panel-heading"><h2>整机运动</h2>${command("整机停车", "MOVE,STOP", "stop")}</div>
        <div class="motion-block">
          <label class="field">直行 / 升降占空比
            <input type="number" id="drive-duty" min="0" max="255" step="1" value="40">
          </label>
          <div class="button-row">
            <button type="button" class="button outline" data-motion="FWD">前进</button>
            <button type="button" class="button outline" data-motion="BACK">后退</button>
            <button type="button" class="button outline" data-motion="UP">上升</button>
            <button type="button" class="button outline" data-motion="DOWN">下降</button>
          </div>
        </div>
        <div class="motion-block">
          <div class="input-row">
            <label class="field">左侧占空比<input type="number" id="left-duty" min="0" max="255" step="1" value="40"></label>
            <label class="field">右侧占空比<input type="number" id="right-duty" min="0" max="255" step="1" value="40"></label>
          </div>
          <div class="button-row">
            <button type="button" class="button outline" data-motion="LEFT">左转</button>
            <button type="button" class="button outline" data-motion="RIGHT">右转</button>
          </div>
        </div>
        <div class="motion-block">
          <div class="input-row">
            <label class="field">前进量<input type="number" id="mix-forward" min="-255" max="255" step="1" value="40"></label>
            <label class="field">转向量<input type="number" id="mix-yaw" min="-255" max="255" step="1" value="10"></label>
            <label class="field">转向增益 (%)<input type="number" id="mix-gain" min="0" max="200" step="1" value="100"></label>
          </div>
          <div class="button-row">
            <button type="button" class="button outline" data-motion="GAIN">设置增益</button>
            <button type="button" class="button primary" data-motion="MIX">执行混控</button>
          </div>
        </div>
      </section>`;
  }

  function sensorPanel(view) {
    const config = telemetry[view];
    return `
      <section class="panel" data-sensor="${config.sensor}">
        <div class="panel-heading sensor-heading">
          <div><h2>采集状态</h2><p class="sample-age">等待查询</p></div>
          ${status(`sensor-state-${view}`, "未查询")}
        </div>
        <div class="metrics">${config.metrics.map(metric).join("")}</div>
        <div class="button-row sensor-actions">
          <button type="button" class="button primary" data-sample="${view}">读取一次</button>
          <button type="button" class="button outline" data-poll="${view}" aria-pressed="false">连续读取</button>
          ${view === "depth" ? '<button type="button" class="button outline" id="zero-depth">水面归零</button>' : ""}
        </div>
        ${view === "imu" ? '<p class="field-hint" id="imu-rate">连续读取目标 30 Hz</p><p class="subtle" id="imu-attitude-reference" hidden>姿态角与趋势已按本次归零显示</p>' : ""}
        ${view === "depth" ? `<p class="field-hint">将探头置于水面并静置，再点击归零。</p>
          <div class="zero-row"><span>归零状态</span>${status("zero-state", "未查询")}</div>` : ""}
        ${view === "range" ? '<p class="field-hint">固件默认接受 50–8000 mm。超量程或盲区返回状态码 5。</p>' : ""}
      </section>
      <section class="panel">
        <div class="panel-heading"><h2>${config.chart}</h2><span class="subtle" id="trace-count-${view}">0 个有效样本</span></div>
        <ul class="legend">${config.traces.map((trace, i) => `<li><i style="--series:${colors[i]}"></i>${trace.label}</li>`).join("")}</ul>
        <div id="trace-${view}" class="trace" role="img" aria-label="${config.chart}"></div>
      </section>
      ${config.groups ? `<section class="panel" data-sensor-details="${config.sensor}">
        <div class="panel-heading"><h2>原始数据分量</h2></div>
        <dl class="component-list">${config.groups.map(([label, axes, indices]) => `
          <dt>${label}</dt><dd>${indices.map((index, i) => `<div><span>${axes[i]}</span><b data-value="${index}">—</b></div>`).join("")}</dd>`).join("")}</dl>
      </section>` : ""}`;
  }

  function combinedPanel() {
    const groups = [
      ["imu", "IMU 姿态", [["横滚", "rad", "roll"], ["俯仰", "rad", "pitch"], ["航向", "rad", "yaw"]]],
      ["depth", "水压与深度", [["相对深度", "m", "depth"], ["绝对压力", "kPa", "pressure"], ["探头温度", "°C", "temperature"]]],
      ["range", "超声波", [["目标距离", "mm", "range"]]],
    ];
    return `
      <section class="panel telemetry-panel">
        <div class="panel-heading"><h2>传感器遥测</h2><div class="button-row">
          <button type="button" class="button primary" id="all-read">读取一次</button>
          <button type="button" class="button outline" data-poll="all" aria-pressed="false">连续读取</button>
        </div></div>
        <div class="combined-grid">${groups.map(([id, title, readings]) => `
          <section class="combined-card sensor-${id}">
            <div class="panel-heading"><h2>${title}</h2>${status(`all-status-${id}`, "未查询")}</div>
            <dl>${readings.map(([label, unit, key]) => `<div><dt>${label}</dt><dd><strong data-all-value="${key}">—</strong> <span>${unit}</span></dd></div>`).join("")}</dl>
            <p class="subtle" id="all-age-${id}">—</p>
            ${id === "imu" ? '<p class="subtle" id="all-attitude-reference" hidden>以本次归零为参考</p>' : ""}
            ${id === "depth" ? '<p class="subtle" id="all-depth-reference">—</p>' : ""}
          </section>`).join("")}</div>
        <div class="packet-details">${status("all-frame-state", "未查询")}<span id="all-rate">目标 30 Hz</span><span id="all-packet">等待二进制回包</span></div>
      </section>
      <section class="panel inline-trend">
        <div class="panel-heading"><h2>姿态趋势</h2><span class="subtle" id="all-trace-count">0 个有效样本</span></div>
        <ul class="legend">${telemetry.imu.traces.map((trace, i) => `<li><i style="--series:${colors[i]}"></i>${trace.label}</li>`).join("")}</ul>
        <div id="trace-all" class="trace" role="img" aria-label="综合遥测姿态趋势"></div>
      </section>`;
  }

  function layout() {
    document.getElementById("app").innerHTML = `
      <a class="skip-link" href="#content">跳到测试区</a>
      <header class="topbar">
        <div class="top-inner">
          <div class="masthead">
            <a class="brand" href="#links"><span class="brand-symbol" aria-hidden="true"></span>
              <span><strong>水下机器人联调</strong><small>ESP32-S3-N16R8</small></span>
            </a>
            <div class="top-actions">
              ${status("mode", "实机模式")}
              <button type="button" class="button quiet" id="simulation">进入模拟</button>
              <button type="button" class="button danger" id="estop">急停</button>
            </div>
          </div>
          <div class="nav-strip"><nav aria-label="测试项目" class="nav">
            ${Object.entries(views).map(([view, spec]) => `<a href="#${view}" data-nav="${view}">${spec.label}</a>`).join("")}
          </nav>
          <div class="drawer-tools">
            <button type="button" data-toggle-drawer="history" aria-expanded="false" aria-controls="history-drawer"><i class="tool-icon chart-icon" aria-hidden="true"></i>历史曲线</button>
            <button type="button" data-toggle-drawer="serial" aria-expanded="false" aria-controls="serial-drawer"><i class="tool-icon serial-icon" aria-hidden="true">&gt;_</i>原始串口</button>
          </div></div>
        </div>
      </header>
      <main id="content" class="workspace" tabindex="-1">
        <section class="intro" aria-labelledby="page-title">
          <canvas class="sea-map" aria-hidden="true" width="840" height="270"></canvas>
          <div class="intro-copy"><h1 id="page-title"></h1><p id="page-description"></p></div>
          <dl class="board-summary" aria-label="当前链路最近一次主板回报">
            <div><dt>控制权</dt><dd id="owner-state">未查询</dd></div>
            <div><dt>PWM</dt><dd id="pwm-state">未查询</dd></div>
            <div><dt>急停</dt><dd id="estop-state">未查询</dd></div>
          </dl>
        </section>
        <div class="source-bar">
          <div class="source-picker"><strong>指令链路</strong>
            <div class="segmented" role="group" aria-label="指令链路">
              ${Object.entries(links).map(([id, link]) => `<button type="button" data-select-link="${id}" aria-pressed="false"><i></i>${link.label}</button>`).join("")}
            </div>
          </div>
          <p class="source-state" id="source-state">未连接</p>
          <label id="fault-control" class="fault-control" hidden>模拟故障
            <select id="fault">
              <option value="NONE">正常</option><option value="IMU">IMU 离线</option>
              <option value="DEPTH">水深校验失败</option><option value="RANGE">超声超量程</option>
            </select>
          </label>
        </div>
        <div class="notice" role="status" id="notice">选择串口后连接设备，或进入模拟模式。</div>
        <div class="bench">
          <div class="view-stack">
            <div data-view-section="links" class="view" hidden>${linkPanel()}</div>
            <div data-view-section="all" class="view" hidden>${combinedPanel()}</div>
            <div data-view-section="vehicle" class="view" hidden><div id="vehicle-view"></div></div>
            <div data-view-section="motors" class="view" hidden>${motorPanel()}</div>
            <div data-view-section="comms" class="view" hidden>${diagnosticsPanel()}</div>
            ${Object.keys(telemetry).map((view) => `<div data-view-section="${view}" class="view" hidden>${sensorPanel(view)}</div>`).join("")}
          </div>
          <dialog id="history-drawer" class="instrument-drawer history-drawer" aria-labelledby="history-heading">
            <div class="drawer-heading"><h2 id="history-heading"><span class="chart-icon" aria-hidden="true"></span>历史数据曲线</h2>
              <div class="drawer-actions">
                <button type="button" class="button danger" data-drawer-estop disabled>急停</button>
                <button type="button" class="drawer-close" data-close-drawer="history" aria-label="关闭历史曲线" autofocus>×</button>
              </div>
            </div><div id="history-content"></div>
          </dialog>
          <dialog id="serial-drawer" class="instrument-drawer console" aria-labelledby="console-heading">
            <div class="console-heading drawer-heading"><h2 id="console-heading"><span aria-hidden="true" class="terminal-icon">&gt;_</span> 原始串口数据</h2>
              <div class="drawer-actions">
                <button type="button" class="button danger" data-drawer-estop disabled>急停</button>
                <button type="button" class="drawer-close" data-close-drawer="serial" aria-label="关闭原始串口" autofocus>×</button>
              </div>
            </div>
            <div class="serial-toolbar"><span>收发记录</span><button type="button" id="clear-log" class="button quiet">清空</button></div>
            <div class="log-columns" aria-hidden="true"><span>时间</span><span>链路</span><span>方向</span><span>数据</span></div>
            <div class="log" id="log" tabindex="0" aria-label="串口收发记录">
              <p class="empty-log" id="empty-log">等待发送指令</p>
            </div>
            <form id="command-form">
              <p id="serial-notice" role="status"></p>
              <label class="field" for="raw-command">手动命令</label>
              <div class="console-input">
                <input type="text" id="raw-command" placeholder="例如 PING" autocomplete="off" spellcheck="false" maxlength="127">
                <button type="submit" class="button primary" id="raw-submit">发送</button>
              </div>
            </form>
          </dialog>
        </div>
      </main>`;
    drawSeaMap(document.querySelector(".sea-map"));
  }

  // Static bathymetric contours behind the workspace heading.
  function drawSeaMap(canvas) {
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    const { width, height } = canvas;
    const step = 7;
    const columns = Math.ceil(width / step) + 1;
    const rows = Math.ceil(height / step) + 1;
    const field = Array.from({ length: rows }, (_, row) => Array.from({ length: columns }, (_, col) => {
      const x = col * step;
      const y = row * step;
      return Math.sin(x / 109 + y / 180) * .9 + Math.cos(y / 76 - x / 123)
        + .33 * Math.cos(x / 59 + y / 83) + .15 * Math.sin(x / 35 - y / 49);
    }));
    for (let level = -24; level <= 24; level++) {
      const z = level / 10;
      ctx.beginPath();
      for (let row = 0; row < rows - 1; row++) {
        for (let col = 0; col < columns - 1; col++) {
          const vertices = [[col, row], [col + 1, row], [col + 1, row + 1], [col, row + 1]];
          let start = true;
          for (let edge = 0; edge < 4; edge++) {
            const [x1, y1] = vertices[edge];
            const [x2, y2] = vertices[(edge + 1) % 4];
            const a = field[y1][x1], b = field[y2][x2];
            if ((z > a) === (z > b)) continue;
            const t = (z - a) / (b - a);
            const x = (x1 + (x2 - x1) * t) * step;
            const y = (y1 + (y2 - y1) * t) * step;
            if (start) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
            start = !start;
          }
        }
      }
      ctx.lineWidth = level % 5 === 0 ? 1.5 : .85;
      ctx.strokeStyle = level % 5 === 0 ? "#6db4a3" : "#478779";
      ctx.stroke();
    }
  }

  globalThis.ROVViews = { views, telemetry, layout };
})();
