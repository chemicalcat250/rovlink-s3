(() => {
  "use strict";

  const { links, motorIds, sensorStatus, commandText } = globalThis.ROVProtocol;
  const { Channel, WebSerialEndpoint } = globalThis.ROVTransport;
  const { DemoBoard, DemoEndpoint } = globalThis.ROVSimulation;
  const { views, telemetry, layout } = globalThis.ROVViews;
  const { drawTrend } = globalThis.ROVCharts;
  const linkIds = Object.keys(links);
  const serialAvailable = window.isSecureContext && "serial" in navigator;
  const $ = (selector) => document.querySelector(selector);
  const $$ = (selector) => Array.from(document.querySelectorAll(selector));
  const nameOf = (id) => links[id].label;
  const isStop = (line) => line === "ESTOP" || line === "MOVE,STOP";
  const entryView = document.body.dataset.view;
  const autoTelemetry = (view) => view === "links" || view === "vehicle";

  let active = "RS485";
  let currentView = null;
  let simulation = null;
  let connecting = null;
  let switching = false;
  let operation = null;
  const priorityInFlight = new Set();
  let polling = null;
  let pollTransfer = null;
  let zeroWatch = null;
  let sensorRender = 0;
  let openDrawer = null;
  const closing = new Set();
  const reports = {};
  const channels = {};

  function emptyReport() {
    return {
      status: null, link: null, estop: null, samples: {}, traces: {},
      orientation: ROVAttitude.createReference(),
      imu: { sequence: 0, angles: null, summary: null, batchSupported: null },
      combined: { sequence: 0, latest: null, trace: [], missed: 0, invalid: 0, lastBad: false, packet: null },
    };
  }

  function setText(element, text, tone) {
    if (element.textContent !== text) element.textContent = text;
    if (element.dataset.tone !== (tone || "")) element.dataset.tone = tone || "";
  }

  function notice(text, tone = "") {
    setText($("#notice"), text, tone);
    if (openDrawer === "serial") setText($("#serial-notice"), text, tone);
  }

  function log(id, direction, message) {
    serialLog.append(id, direction, message);
  }

  function setDrawer(next) {
    const previous = openDrawer;
    openDrawer = next;
    for (const button of $$("[data-toggle-drawer]")) {
      const name = button.dataset.toggleDrawer;
      const open = name === next;
      button.setAttribute("aria-expanded", String(open));
      const dialog = $(`#${name}-drawer`);
      if (open && !dialog.open) dialog.showModal();
      if (!open && dialog.open) dialog.close();
    }
    historyPanel.setVisible(next === "history");
    serialLog.setVisible(next === "serial");
    if (next === "serial") setText($("#serial-notice"), "", "");
    vehicle.setVisible(currentView === "vehicle" && !next);
    if (next) $(`[data-close-drawer="${next}"]`).focus({ preventScroll: true });
    else if (previous) $(`[data-toggle-drawer="${previous}"]`).focus({ preventScroll: true });
    scheduleSensorRender();
  }

  function renderSections(ready) {
    document.body.dataset.view = currentView;
    document.body.dataset.ready = String(ready);
    let visible = [currentView];
    if (currentView === "links" && ready) visible = ["all", "motors"];
    if (currentView === "links") {
      $("#page-description").textContent = ready ? "监测传感器读数，控制三台推进器。" : views.links.description;
    }
    if (currentView === "comms") visible = ["links", "comms"];
    for (const section of $$("[data-view-section]")) section.hidden = !visible.includes(section.dataset.viewSection);
    vehicle.setVisible(currentView === "vehicle" && !openDrawer);
  }

  function renderControls() {
    const ready = channels[active].connected;
    renderSections(ready);
    historyPanel.setActive(active);
    const locked = Boolean(operation || priorityInFlight.size || switching);
    const stoppingHere = priorityInFlight.has(active);
    for (const id of linkIds) {
      const connected = channels[id].connected;
      setText($(`#link-${id}`), connected ? (simulation ? "模拟连接" : "已连接")
        : connecting === id ? "正在连接" : closing.has(id) ? "正在断开" : "未连接",
      connected ? "good" : connecting === id ? "warm" : "");
      const selector = $(`[data-select-link="${id}"]`);
      selector.setAttribute("aria-pressed", String(id === active));
      selector.dataset.connected = String(connected);
      const portButton = $(`[data-port="${id}"]`);
      portButton.textContent = connected ? "断开串口" : "选择串口";
      portButton.setAttribute("aria-label", `${connected ? "断开" : "连接"} ${nameOf(id)}`);
      portButton.hidden = Boolean(simulation);
      portButton.disabled = Boolean(simulation || connecting || switching || closing.has(id) || (!serialAvailable && !connected));
    }
    setText($("#mode"), simulation ? "模拟模式" : "实机模式", simulation ? "good" : "");
    $("#simulation").textContent = simulation ? "退出模拟" : "进入模拟";
    $("#simulation").disabled = Boolean(connecting || switching || closing.size);
    $("#fault-control").hidden = !simulation;
    $("#serial-hint").textContent = simulation ? "两条测试链路都连接到同一台模拟主板。"
      : serialAvailable ? "RS485 选择 USB–RS485 转接器。LoRa 选择地面端电台的串口。"
        : "此浏览器上下文无法打开串口。请用桌面 Chrome / Edge 打开本地页面，或进入模拟模式。";
    $("#source-state").textContent = ready ? `${nameOf(active)} · ${simulation ? "模拟连接" : "串口已打开"}`
      : `${nameOf(active)} · 未连接`;
    $("#estop").disabled = !ready || stoppingHere || switching;
    for (const button of $$("[data-drawer-estop]")) button.disabled = $("#estop").disabled;
    $("#raw-submit").disabled = !ready || locked;
    $("#all-read").disabled = !ready || locked;
    $("#zero-depth").disabled = !ready || locked || Boolean(zeroWatch);
    $("#arbitration").disabled = locked || !linkIds.every((id) => channels[id].connected);
    for (const button of $$("[data-command], [data-motor-action], [data-motion], [data-sample]")) {
      button.disabled = !ready || (button.dataset.command === "MOVE,STOP" ? stoppingHere || switching : locked);
    }
    for (const button of $$("[data-poll]")) {
      const running = polling?.view === button.dataset.poll;
      button.textContent = running ? "停止连续读取" : "连续读取";
      button.setAttribute("aria-pressed", String(running));
      button.disabled = !running && (!ready || priorityInFlight.size || switching || Boolean(zeroWatch));
    }
  }

  function renderBoard() {
    const report = reports[active];
    const { status, link, estop } = report;
    setText($("#owner-state"), link ? (link.owner === "NONE" ? "空闲" : nameOf(link.owner)) : "未查询");
    setText($("#pwm-state"), link?.pwm === "READY" ? "就绪" : link?.pwm === "PWM_FAULT" ? "故障" : "未查询",
      link?.pwm === "READY" ? "good" : link?.pwm === "PWM_FAULT" ? "bad" : "");
    setText($("#estop-state"), estop === null ? "未查询" : estop ? "已锁定" : "未锁定", estop ? "bad" : "");
    for (const [i, id] of motorIds.entries()) {
      const motor = status?.motors?.[i];
      setText($(`#state-${id}`), motor ? (motor.running ? "运行" : "停止") : "未查询", motor?.running ? "good" : "");
      $(`#reported-${id}`).textContent = motor
        ? `主板回报 · ${motor.duty ?? "—"} / 255 · ${motor.direction ?? "—"}`
        : "主板回报 · —";
    }
  }

  function displayValue(value, decimals) {
    if (value === null || value === undefined) return "—";
    return Math.abs(value) >= 1e5 ? value.toExponential(3) : value.toFixed(decimals);
  }

  function zeroAttitude() {
    const { combined, orientation } = reports[active];
    if (!channels[active].connected || !ROVAttitude.canZero(combined.latest)) {
      notice("等待新的有效 IMU 姿态后再归零。", "warm");
      return;
    }
    orientation.capture(combined.latest.attitude.angles);
    historyPanel.refreshOrientation();
    renderSensor();
    notice(`${nameOf(active)} 姿态已归零，当前车头方向设为正前方。`, "good");
  }

  function renderCombined() {
    const { combined, orientation } = reports[active];
    const frame = combined.latest;
    const state = polling?.view === "all" && polling.id === active ? polling : null;
    const rate = state?.measuredRate;
    const packet = combined.packet;
    setText($("#all-frame-state"), combined.lastBad ? "坏帧已丢弃" : packet ? "CRC16 已校验" : "未查询",
      combined.lastBad ? "bad" : packet ? "good" : "");
    $("#all-rate").textContent = `目标 30 Hz${state
      ? (rate == null ? " · 统计实收速率中" : ` · 实收 ${rate.toFixed(1)} 样本/秒`) : ""}`;
    $("#all-packet").textContent = packet
      ? `最近回包 ${packet.wireBytes} B · ${packet.frames.length} 帧 · 跳过 ${combined.missed} 帧 · 坏包 ${combined.invalid}`
      : combined.invalid ? `已丢弃 ${combined.invalid} 个坏包，等待有效回包` : "等待二进制回包";
    for (const [id, reading] of [["imu", frame?.attitude], ["depth", frame?.depth], ["range", frame?.range]]) {
      setText($(`#all-status-${id}`), reading ? sensorStatus[reading.status] : "未查询",
        !reading ? "" : reading.status === 0 ? "good" : "bad");
      $(`#all-age-${id}`).textContent = !reading ? "—" : reading.ageMs === null ? "尚无有效样本"
        : `${reading.status === 0 ? "样本年龄" : "最近有效样本年龄"} ${reading.ageLowerBound ? "≥" : "约 "}${reading.ageMs} ms`;
    }
    const [roll, pitch, yaw] = orientation.angles(frame?.attitude.angles) || [];
    $("#all-attitude-reference").hidden = !orientation.calibrated;
    const values = [
      ["roll", roll, 3], ["pitch", pitch, 3], ["yaw", yaw, 3],
      ["depth", frame?.depth.depthM, 3], ["pressure", frame?.depth.pressureKpa, 2],
      ["temperature", frame?.depth.temperatureC, 2], ["range", frame?.range.distanceMm, 0],
    ];
    for (const [key, value, digits] of values) {
      $(`[data-all-value="${key}"]`).textContent = displayValue(value, digits);
    }
    $("#all-depth-reference").textContent = frame ? `参考 ${frame.depth.surfaceKpa.toFixed(2)} kPa · ${frame.depth.zeroed ? "已归零" : "按标准气压估算"}` : "—";
    $("#all-trace-count").textContent = `${combined.trace.length} 个有效样本`;
    if (currentView === "all") drawTrend($("#trace-all"), combined.trace, telemetry.imu, orientation);
  }

  function scheduleSensorRender() {
    if (sensorRender) return;
    sensorRender = requestAnimationFrame(() => {
      sensorRender = 0;
      renderSensor();
    });
  }

  function renderSensor() {
    if (openDrawer) return;
    if (currentView === "vehicle") {
      vehicle.update(reports[active].combined.latest, reports[active].orientation);
      return;
    }
    if (currentView === "all" || (currentView === "links" && channels[active].connected)) {
      renderCombined();
      return;
    }
    const config = telemetry[currentView];
    if (!config) return;
    const report = reports[active];
    const sample = report.samples[config.sensor];
    const isImu = config.sensor === "IMU";
    const angles = isImu ? report.orientation.angles(report.imu.angles) : null;
    const latest = isImu ? report.imu.summary : sample;
    const section = $(`[data-view-section="${currentView}"]`);
    const sampleTone = !latest ? "" : latest.status === 0 ? "good" : latest.age === -1 ? "warm" : "bad";
    setText($(`#sensor-state-${currentView}`), latest ? sensorStatus[latest.status] : "未查询", sampleTone);
    section.querySelector(".sample-age").textContent = !latest ? "等待查询"
      : latest.age === -1 ? "尚无有效样本"
        : `${latest.status === 0 ? "样本年龄" : "最近有效样本年龄"} · ${latest.age} ms（主板回报）`;
    for (const element of section.querySelectorAll("[data-value]")) {
      const field = element.dataset.value;
      let value = sample?.values[Number(field)];
      let decimals = 3;
      if (isImu && Number(field) >= 13) value = angles?.[Number(field) - 13];
      if (field === "norm" && sample?.age >= 0) value = Math.hypot(...sample.values.slice(0, 3));
      if (field === "surface") value = sample?.surface;
      if (field === "meters" && sample?.age >= 0) value = sample.values[0] / 1000;
      if (currentView === "range" && field === "0") decimals = 0;
      if (currentView === "imu" && [6, 7, 8].includes(Number(field))) decimals = 0;
      if (currentView === "depth" && field === "1") decimals = 2;
      element.textContent = displayValue(value, decimals);
    }
    if (isImu) {
      $("#imu-attitude-reference").hidden = !report.orientation.calibrated;
      const imuPoll = polling?.view === "imu" && polling.id === active ? polling : null;
      const label = report.imu.batchSupported === false ? "逐条读取" : "目标 30 Hz";
      const measured = imuPoll?.measuredRate;
      $("#imu-rate").textContent = imuPoll
        ? `${label} · ${measured == null ? "统计实收速率中" : `实收 ${measured.toFixed(1)} ${report.imu.batchSupported === false ? "条/秒" : "样本/秒"}`}`
        : "连续读取时以 30 Hz 接收姿态样本";
    }
    if (currentView === "depth") {
      $("#depth-reference").textContent = !sample || sample.age === -1 ? "等待有效样本"
        : sample.zeroed ? "按本次水面参考计算" : "按标准气压估算";
      const zeroLabels = { IDLE: "待归零", BUSY: "采集中", OK: "归零成功", FAILED: "归零失败" };
      const phase = sample?.zeroState || (zeroWatch?.id === active ? "BUSY" : null);
      setText($("#zero-state"), phase ? zeroLabels[phase] : "未查询",
        phase === "OK" ? "good" : phase === "FAILED" ? "bad" : phase === "BUSY" ? "warm" : "");
    }
    const trace = report.traces[config.sensor] || [];
    $(`#trace-count-${currentView}`).textContent = `${trace.length} 个有效样本`;
    drawTrend($(`#trace-${currentView}`), trace, config, isImu ? report.orientation : null);
  }

  function appendImuBatch(report, response) {
    const imu = report.imu;
    imu.summary = response;
    imu.batchSupported = true;
    if (response.age < 0) {
      imu.sequence = 0;
      imu.angles = null;
      delete report.samples.IMU;
      delete report.traces.IMU;
      return;
    }
    const { firstSequence, samples } = response;
    if (!samples.length) return;
    const trace = report.traces.IMU || (report.traces.IMU = []);
    let previous = trace.at(-1);
    const newest = samples.at(-1);
    if (previous) {
      const elapsed = (newest.sampleMs - previous.sampleMs) >>> 0;
      if (previous.sampleMs === undefined || firstSequence <= imu.sequence || elapsed >= 0x80000000) {
        trace.length = 0;
        previous = null;
      }
    }
    const latestTime = previous
      ? previous.time + ((newest.sampleMs - previous.sampleMs) >>> 0)
      : Date.now() - response.age;
    for (const { sampleMs, angles } of samples) {
      const time = latestTime - ((newest.sampleMs - sampleMs) >>> 0);
      trace.push({ time, sampleMs, values: angles });
    }
    trace.splice(0, Math.max(0, trace.length - 180));
    imu.sequence = firstSequence + samples.length - 1;
    imu.angles = newest.angles;
  }

  function appendCombined(combined, packet) {
    combined.packet = packet;
    combined.lastBad = false;
    const newest = packet.frames.at(-1);
    if (!newest) return 0;
    if (combined.latest && (newest.sequence < combined.sequence
          || ((newest.atMs - combined.latest.atMs) >>> 0) >= 0x80000000)) {
      combined.latest = null;
      combined.sequence = 0;
      combined.missed = 0;
      combined.trace.length = 0;
    }
    const next = packet.frames.filter((frame) => frame.sequence > combined.sequence);
    if (!next.length) return 0;
    if (combined.sequence) combined.missed += next[0].sequence - combined.sequence - 1;
    const endTime = combined.latest
      ? combined.latest.time + ((newest.atMs - combined.latest.atMs) >>> 0)
      : Date.now();
    for (const frame of next) {
      if (frame.attitude.status === 0 && frame.attitude.angles) {
        const time = endTime - ((newest.atMs - frame.atMs) >>> 0);
        combined.trace.push({ time, values: frame.attitude.angles });
      }
    }
    combined.trace.splice(0, Math.max(0, combined.trace.length - 180));
    combined.latest = { ...newest, time: endTime };
    combined.sequence = newest.sequence;
    return next.length;
  }

  function applyReply(id, response, rateState = null, detailsOnly = false) {
    const report = reports[id];
    historyPanel.record(id, response, detailsOnly);
    const motorChanged = response.kind === "ack"
      && /^(?:OK,(?:M[124]|MOTION|MIXCFG),|OK,(?:ESTOP|RESET)$)/.test(response.raw);
    if (motorChanged) {
      for (const other of linkIds) {
        if (other === id) continue;
        reports[other].status = null;
        reports[other].link = null;
        reports[other].estop = null;
      }
    }
    if (response.kind === "status") {
      report.status = response;
      report.estop = response.estop;
    } else if (response.kind === "link") {
      report.link = response;
    } else if (response.kind === "telemetry") {
      const received = appendCombined(report.combined, response);
      if (rateState) measureSampleRate(rateState, received);
    } else if (response.kind === "sensor") {
      const { sensor } = response;
      if (sensor === "IMU_BATCH") {
        appendImuBatch(report, response);
      } else {
        report.samples[sensor] = response;
        if (sensor === "IMU") {
          report.imu.summary = response;
          report.imu.angles = response.age >= 0 ? response.values.slice(13, 16) : null;
        }
        if (response.status === 0 && response.age >= 0 && (sensor !== "IMU" || !report.imu.batchSupported)) {
          const points = report.traces[sensor] || (report.traces[sensor] = []);
          const stamp = Date.now() - response.age;
          if (!points.length || stamp > points.at(-1).time) {
            points.push({ time: stamp, values: sensor === "IMU" ? report.imu.angles : response.values });
            if (points.length > 60) points.shift();
          }
        }
      }
    } else if (["OK,ESTOP", "OK,MOTION,STOP", "OK,RESET"].includes(response.raw)) {
      const motors = report.status?.motors || motorIds.map(() => ({ duty: null, direction: null }));
      report.status = { motors: motors.map((motor) => ({ ...motor, running: false })) };
      report.link = { owner: "NONE", pwm: report.link?.pwm };
      if (response.raw === "OK,ESTOP") report.estop = true;
      if (response.raw === "OK,RESET") report.estop = false;
    } else if (response.raw === "OK,ZERO,DEPTH,STARTED" && report.samples.DEPTH) {
      report.samples.DEPTH.zeroState = "BUSY";
    }
    if (motorChanged || (id === active && ["status", "link"].includes(response.kind))) renderBoard();
    if (id === active && ["telemetry", "sensor"].includes(response.kind)) scheduleSensorRender();
  }

  function showView() {
    const hash = location.hash.slice(1);
    if (hash === "content" && currentView) return;
    const next = Object.hasOwn(views, hash) ? hash : entryView;
    const changed = currentView !== next;
    if (changed && !(polling?.view === "all" && (autoTelemetry(next) || next === "all"))) stopPolling();
    currentView = next;
    for (const item of $$("[data-nav]")) {
      if (item.dataset.nav === next) item.setAttribute("aria-current", "page");
      else item.removeAttribute("aria-current");
    }
    const { title, description } = views[next];
    $("#page-title").textContent = title;
    $("#page-description").textContent = description;
    document.title = `${title} | 水下机器人联调`;
    renderControls();
    renderSensor();
    if (changed) startOverview();
  }

  function startOverview(announce = true) {
    if (autoTelemetry(currentView) && channels[active].connected && !polling && !switching && !zeroWatch) {
      startPolling("all", announce);
    }
  }

  function selectLink(id) {
    if (active === id) return;
    stopPolling();
    stopZeroWatch();
    if (operation?.motorStart) cancelOperation();
    active = id;
    renderControls();
    renderBoard();
    renderSensor();
    notice(`已选择 ${nameOf(id)}。`, channels[id].connected ? "good" : "");
    startOverview();
  }

  function linked(id) {
    historyPanel.beginSession(id, Boolean(simulation), reports[id].orientation);
    if (!channels[active].connected) active = id;
    renderControls();
    renderBoard();
    renderSensor();
  }

  function unlinked(id, reason) {
    reports[id] = emptyReport();
    if (polling?.id === id) stopPolling();
    if (zeroWatch?.id === id) stopZeroWatch();
    const wasActive = id === active;
    if (wasActive && !switching) {
      active = linkIds.find((candidate) => channels[candidate].connected) || id;
    }
    log(id, "SYS", reason);
    if (!switching) notice(`${nameOf(id)} 已断开。实机固件会保持最后一次推进器输出。`, "warm");
    renderControls();
    renderBoard();
    renderSensor();
    if (wasActive) startOverview();
  }

  async function togglePort(id) {
    const channel = channels[id];
    if (simulation || connecting || switching || closing.has(id)) return;
    if (channel.connected) {
      closing.add(id);
      renderControls();
      try {
        await channel.disconnect();
      } finally {
        closing.delete(id);
        renderControls();
      }
      return;
    }
    if (!serialAvailable) return;
    connecting = id;
    renderControls();
    try {
      const port = await navigator.serial.requestPort();
      if (linkIds.some((candidate) => channels[candidate].endpoint?.port === port)) {
        throw new Error("此串口已分配给另一条链路");
      }
      const endpoint = new WebSerialEndpoint(port);
      await endpoint.open(links[id].baud);
      channel.attach(endpoint);
      endpoint.start();
      log(id, "SYS", `串口已打开 · ${links[id].baud} baud · 8N1`);
      notice(`${nameOf(id)} 已连接，可发送握手指令。`, "good");
    } catch (error) {
      const message = error.name === "NotFoundError" ? "未选择串口" : error.message;
      notice(`${nameOf(id)} · ${message}`, error.name === "NotFoundError" ? "" : "bad");
    } finally {
      connecting = null;
      renderControls();
      if (channel.connected && active === id) startOverview();
    }
  }

  async function toggleSimulation() {
    if (switching || connecting || closing.size) return;
    if (!simulation && linkIds.some((id) => channels[id].connected)) {
      notice("先停车并断开实机串口，再进入模拟。", "warm");
      return;
    }
    switching = true;
    stopPolling();
    stopZeroWatch();
    cancelOperation();
    renderControls();
    if (simulation) {
      await Promise.all(linkIds.map((id) => channels[id].disconnect("模拟连接已结束")));
      simulation = null;
      notice("已退出模拟，可以选择实机串口。");
    } else {
      simulation = new DemoBoard();
      for (const id of linkIds) {
        reports[id] = emptyReport();
        channels[id].attach(new DemoEndpoint(simulation, id));
        log(id, "SYS", "模拟主板已连接");
      }
      $("#fault").value = "NONE";
      notice("模拟已就绪，可以验证双链路、推进器与传感器。", "good");
    }
    switching = false;
    renderControls();
    renderBoard();
    renderSensor();
    startOverview();
  }

  function abortError() {
    const error = new Error("本次操作已取消");
    error.name = "AbortError";
    return error;
  }

  function cancelOperation() {
    if (operation) operation.cancelled = true;
    for (const id of linkIds) channels[id].cancelNormal();
  }

  async function operate(work, message = "", motorStart = false) {
    if (operation || priorityInFlight.size || switching) return false;
    const job = { cancelled: false, motorStart };
    operation = job;
    renderControls();
    if (message) notice(message);
    const send = async (id, line, allowError = false) => {
      if (job.cancelled) throw abortError();
      let reply;
      try {
        reply = await channels[id].request(line);
      } catch (error) {
        if (error.name === "TelemetryFrameError") noteBadPacket(id);
        throw error;
      }
      if (job.cancelled) throw abortError();
      applyReply(id, reply);
      if (reply.kind === "error" && !allowError) throw new Error(`ERR,${reply.code} · ${reply.text}`);
      return reply;
    };
    try {
      if (pollTransfer) await pollTransfer.catch(() => {});
      if (job.cancelled) return false;
      const result = await work(send, job);
      if (job.cancelled) return false;
      if (result) notice(result, "good");
      return true;
    } catch (error) {
      if (error.name !== "AbortError" && !job.cancelled) notice(error.message, "bad");
      return false;
    } finally {
      if (operation === job) operation = null;
      renderControls();
    }
  }

  async function priorityStop(command) {
    const id = active;
    if (!channels[id].connected || priorityInFlight.has(id) || switching) return;
    const resumeOverview = autoTelemetry(currentView) && polling?.view === "all" && polling.id === id;
    priorityInFlight.add(id);
    cancelOperation();
    stopPolling();
    stopZeroWatch();
    renderControls();
    const label = command === "ESTOP" ? "急停" : "停车";
    notice(`${nameOf(id)} 正在发送${label}，等待主板确认。`, "warm");
    let confirmed = false;
    try {
      const reply = await channels[id].request(command, true);
      applyReply(id, reply);
      confirmed = true;
      if (id === active) notice(`${nameOf(id)} 主板已确认${label}。`, "good");
    } catch (error) {
      log(id, "SYS", error.message);
      if (id === active) notice(`${nameOf(id)} ${label}未获确认，请通过另一条链路或现场停机。`, "bad");
    } finally {
      priorityInFlight.delete(id);
      renderControls();
      if (confirmed && resumeOverview && active === id) startOverview(false);
    }
  }

  async function refreshBoard(send, id) {
    await send(id, "STATUS");
    await send(id, "LINK");
  }

  function runCommand(input) {
    let line;
    try {
      line = commandText(input);
    } catch (error) {
      notice(error.message, "bad");
      return;
    }
    if (isStop(line)) {
      void priorityStop(line);
      return;
    }
    if (["ZERO,DEPTH", "z", "Z"].includes(line)) {
      void startZero(line);
      return;
    }
    const id = active;
    void operate(async (send) => {
      const reply = await send(id, line);
      if (line === "HELLO" || line === "RESET" || /^(?:M[124],|MOVE,|MIXCFG,)/.test(line)) {
        await refreshBoard(send, id);
      }
      return `${nameOf(id)} 已收到 ${reply.raw.split(",").slice(0, 2).join(",")} 回包。`;
    }, `等待 ${nameOf(id)} 回包…`);
  }

  function integerInput(id) {
    const input = $(`#${id}`);
    const value = input.valueAsNumber;
    if (!Number.isInteger(value) || value < Number(input.min) || value > Number(input.max)) {
      input.focus();
      throw new Error(`请填写 ${input.min}～${input.max} 范围内的整数`);
    }
    return value;
  }

  function runMotor(button) {
    const motor = button.closest("[data-motor]").dataset.motor;
    const action = button.dataset.motorAction;
    const direction = $(`#dir-${motor}`).value;
    try {
      if (action === "start") {
        const duty = integerInput(`duty-${motor}`);
        const id = active;
        void operate(async (send) => {
          await send(id, `${motor},DIR,${direction}`);
          await send(id, `${motor},SPD,${duty}`);
          await send(id, `${motor},ON`);
          await refreshBoard(send, id);
          return `${motor} 启动指令已获确认。`;
        }, `${motor} 正在设置方向和占空比…`, true);
      } else if (action === "duty") {
        runCommand(`${motor},SPD,${integerInput(`duty-${motor}`)}`);
      } else if (action === "dir") {
        runCommand(`${motor},DIR,${direction}`);
      } else {
        runCommand(`${motor},OFF`);
      }
    } catch (error) {
      notice(error.message, "bad");
    }
  }

  function runMotion(action) {
    try {
      if (action === "GAIN") {
        runCommand(`MIXCFG,${integerInput("mix-gain")}`);
      } else if (action === "MIX") {
        runCommand(`MOVE,MIX,${integerInput("mix-forward")},${integerInput("mix-yaw")}`);
      } else if (["LEFT", "RIGHT"].includes(action)) {
        runCommand(`MOVE,${action},${integerInput("left-duty")},${integerInput("right-duty")}`);
      } else {
        runCommand(`MOVE,${action},${integerInput("drive-duty")}`);
      }
    } catch (error) {
      notice(error.message, "bad");
    }
  }

  function stopPolling() {
    if (polling) clearTimeout(polling.timer);
    polling = null;
  }

  function measureSampleRate(state, count) {
    const now = performance.now();
    if (state.rateStart === null) {
      state.rateStart = now;
      return;
    }
    state.received.push({ time: now, count });
    const cutoff = Math.max(state.rateStart, now - 3000);
    while (state.received.length && state.received[0].time <= cutoff) state.received.shift();
    if (now - cutoff >= 1000) {
      const samples = state.received.reduce((sum, packet) => sum + packet.count, 0);
      state.measuredRate = 1000 * samples / (now - cutoff);
    }
  }

  function startPolling(view, announce = true) {
    if (polling) {
      stopPolling();
      renderControls();
      renderSensor();
      notice("连续读取已停止。");
      return;
    }
    const state = { view, id: active, nextDetailsAt: 0, rateStart: null, received: [], retryingAfterTimeout: false };
    // Read board state once on entering the overview. All automatic commands are read-only.
    const boardQueries = autoTelemetry(currentView) ? ["STATUS", "LINK"] : [];
    polling = state;
    renderControls();
    renderSensor();
    if (announce) notice(`${nameOf(state.id)} 正在连续读取。`, "good");
    const tick = async () => {
      if (polling !== state) return;
      if (operation || priorityInFlight.size || pollTransfer) {
        state.timer = setTimeout(tick, 50);
        return;
      }
      const id = state.id;
      const imu = reports[id].imu;
      const isImu = view === "imu";
      const isCombined = view === "all";
      const started = performance.now();
      const batch = isImu && (imu.batchSupported === null || (imu.batchSupported && started < state.nextDetailsAt));
      const boardQuery = boardQueries.shift();
      // The combined packet omits accelerometer, gyro, magnetometer and quaternion fields.
      const detail = !boardQuery && isCombined && reports[id].combined.latest && started >= state.nextDetailsAt;
      if (detail) state.nextDetailsAt = started + (id === "RS485" ? 500 : 4000);
      const line = boardQuery || (detail ? "SENS,IMU" : isCombined ? `SENS,ALL,${reports[id].combined.sequence}`
        : batch ? `SENS,IMU_BATCH,${imu.sequence}` : `SENS,${telemetry[view].sensor}`);
      try {
        const transfer = channels[id].request(line);
        pollTransfer = transfer;
        const response = await transfer;
        if (polling !== state) return;
        if (response.kind === "error") {
          if (detail && ["UNKNOWN_COMMAND", "UNKNOWN_SENSOR"].includes(response.code)) {
            state.nextDetailsAt = Infinity;
          } else if (batch && ["UNKNOWN_COMMAND", "UNKNOWN_SENSOR"].includes(response.code)) {
            imu.batchSupported = false;
            renderSensor();
          } else {
            throw new Error(`ERR,${response.code} · ${response.text}`);
          }
        } else {
          if (isImu && (batch || imu.batchSupported === false)) {
            measureSampleRate(state, batch ? response.samples.length : Number(response.status === 0));
          }
          if (isImu && !batch) state.nextDetailsAt = performance.now() + (id === "RS485" ? 2000 : 5000);
          applyReply(id, response, isCombined ? state : null, Boolean(detail));
          if (state.retryingAfterTimeout) {
            state.retryingAfterTimeout = false;
            notice(`${nameOf(id)} 已恢复连续读取。`, "good");
          }
        }
        // Follow the firmware's acquisition periods. The radio needs a turnaround gap.
        const period = isImu || isCombined ? 1000 / 30 : view === "depth" ? 200 : 500;
        const spacing = Math.max(id === "LORA" ? 30 : 0, period - (performance.now() - started));
        state.timer = setTimeout(tick, spacing);
      } catch (error) {
        if (polling !== state) return;
        if (isCombined && error.name === "TelemetryFrameError") {
          noteBadPacket(id);
          state.timer = setTimeout(tick, 100);
          return;
        }
        if (isCombined && error.name === "TimeoutError") {
          state.retryingAfterTimeout = true;
          notice(`${nameOf(id)} 遥测回包超时，正在重试。`);
          state.timer = setTimeout(tick, 100);
          return;
        }
        stopPolling();
        renderControls();
        renderSensor();
        notice(error.message, "bad");
      } finally {
        pollTransfer = null;
      }
    };
    void tick();
  }

  function noteBadPacket(id) {
    const combined = reports[id].combined;
    ++combined.invalid;
    combined.lastBad = true;
    if (id === active) scheduleSensorRender();
  }

  function stopZeroWatch() {
    if (zeroWatch) clearTimeout(zeroWatch.timer);
    zeroWatch = null;
  }

  async function startZero(command = "ZERO,DEPTH") {
    if (operation || priorityInFlight.size || zeroWatch) return;
    const id = active;
    stopPolling();
    const ok = await operate(async (send) => {
      await send(id, command);
      return "主板已开始采集 8 个归零样本。";
    }, "正在请求水面归零…");
    if (!ok || !channels[id].connected || active !== id || priorityInFlight.size) return;
    const watch = { id, deadline: Date.now() + 18000 };
    zeroWatch = watch;
    renderControls();
    renderSensor();
    const tick = async () => {
      if (zeroWatch !== watch) return;
      if (Date.now() >= watch.deadline) {
        stopZeroWatch();
        renderControls();
        notice("归零结果待确认，可再次读取水深状态。", "warm");
        return;
      }
      if (operation || priorityInFlight.size) {
        watch.timer = setTimeout(tick, 200);
        return;
      }
      let phase;
      const received = await operate(async (send) => { phase = (await send(id, "SENS,DEPTH")).zeroState; });
      if (zeroWatch !== watch) return;
      if (received && phase === "BUSY") {
        watch.timer = setTimeout(tick, id === "RS485" ? 450 : 800);
      } else {
        stopZeroWatch();
        renderControls();
        renderSensor();
        if (received) notice(phase === "OK" ? "归零成功，已更新水面参考压力。"
          : phase === "FAILED" ? "归零失败，主板保留了原水面参考压力。" : "归零状态已重置，请检查主板。",
        phase === "OK" ? "good" : "bad");
      }
    };
    watch.timer = setTimeout(tick, 450);
  }

  function testArbitration() {
    const steps = ["ready", "owner", "blocked", "switch"];
    for (const step of steps) setText($(`#arb-${step}`), "待测");
    void operate(async (send, job) => {
      let step = "ready";
      const acquired = new Set();
      const pass = () => { setText($(`#arb-${step}`), "通过", "good"); };
      try {
        const directions = {};
        for (const id of linkIds) {
          const status = await send(id, "STATUS");
          const link = await send(id, "LINK");
          if (status.estop || status.motors.some((motor) => motor.running) || link.pwm !== "READY" || link.owner !== "NONE") {
            throw new Error("两端均需报告停车、PWM 就绪且控制权为空");
          }
          directions[id] = status.motors[0].direction;
        }
        pass();
        step = "owner";
        await send("RS485", `M1,DIR,${directions.RS485}`);
        acquired.add("RS485");
        if ((await send("RS485", "LINK")).owner !== "RS485") throw new Error("RS485 控制权待确认");
        pass();
        step = "blocked";
        const blocked = await send("LORA", `M1,DIR,${directions.LORA}`, true);
        if (blocked.code !== "BUSY") {
          if (blocked.kind === "ack") acquired.add("LORA");
          throw new Error("LoRa 未返回 ERR,BUSY，请核对两端是否连接同一块主板");
        }
        pass();
        step = "switch";
        await send("LORA", "MOVE,STOP");
        acquired.delete("RS485");
        await send("LORA", `M1,DIR,${directions.LORA}`);
        acquired.add("LORA");
        if ((await send("LORA", "LINK")).owner !== "LORA") throw new Error("LoRa 控制权待确认");
        await send("LORA", "MOVE,STOP");
        acquired.delete("LORA");
        const finalStatus = await send("RS485", "STATUS");
        const finalLink = await send("RS485", "LINK");
        if (finalStatus.motors.some((motor) => motor.running) || finalLink.owner !== "NONE") {
          throw new Error("测试后的停车与控制权释放待确认");
        }
        pass();
        return "双链路仲裁测试通过，整机已停车并释放控制权。";
      } catch (error) {
        if (!job.cancelled) setText($(`#arb-${step}`), "未通过", "bad");
        for (const id of acquired) {
          if (job.cancelled || !channels[id].connected) continue;
          try {
            await send(id, "MOVE,STOP");
          } catch (cleanupError) {
            log(id, "SYS", `测试后的停车未确认 · ${cleanupError.message}`);
          }
        }
        throw error;
      }
    }, "正在核对两条链路的停车状态…");
  }

  layout();
  const vehicle = ROVVehicle.create($("#vehicle-view"), { onZero: zeroAttitude });
  const serialLog = ROVSerialLog.create($("#log"));
  const historyPanel = ROVHistory.create($("#history-content"));
  for (const id of linkIds) {
    reports[id] = emptyReport();
    channels[id] = new Channel(id, { log, changed: linked, closed: unlinked });
  }
  $("#simulation").addEventListener("click", () => void toggleSimulation());
  $("#estop").addEventListener("click", () => void priorityStop("ESTOP"));
  for (const button of $$("[data-drawer-estop]")) button.addEventListener("click", () => {
    setDrawer(null);
    void priorityStop("ESTOP");
  });
  $("#arbitration").addEventListener("click", testArbitration);
  $("#clear-log").addEventListener("click", () => serialLog.clear());
  for (const button of $$("[data-toggle-drawer]")) {
    button.addEventListener("click", () => setDrawer(openDrawer === button.dataset.toggleDrawer ? null : button.dataset.toggleDrawer));
  }
  for (const button of $$("[data-close-drawer]")) button.addEventListener("click", () => setDrawer(null));
  for (const dialog of $$("dialog.instrument-drawer")) {
    dialog.addEventListener("cancel", (event) => {
      event.preventDefault();
      setDrawer(null);
    });
    dialog.addEventListener("click", (event) => {
      if (event.target === dialog && event.clientX < dialog.getBoundingClientRect().left) setDrawer(null);
    });
  }
  $("#all-read").addEventListener("click", () => runCommand(`SENS,ALL,${reports[active].combined.sequence}`));
  $("#zero-depth").addEventListener("click", () => void startZero());
  $("#fault").addEventListener("change", (event) => {
    if (simulation) simulation.setFault(event.target.value);
  });
  $("#command-form").addEventListener("submit", (event) => {
    event.preventDefault();
    runCommand($("#raw-command").value);
  });
  for (const button of $$("[data-port]")) button.addEventListener("click", () => void togglePort(button.dataset.port));
  for (const button of $$("[data-select-link]")) button.addEventListener("click", () => selectLink(button.dataset.selectLink));
  for (const button of $$("[data-command]")) button.addEventListener("click", () => runCommand(button.dataset.command));
  for (const button of $$("[data-motor-action]")) button.addEventListener("click", () => runMotor(button));
  for (const button of $$("[data-motion]")) button.addEventListener("click", () => runMotion(button.dataset.motion));
  for (const button of $$("[data-sample]")) button.addEventListener("click", () => runCommand(`SENS,${telemetry[button.dataset.sample].sensor}`));
  for (const button of $$("[data-poll]")) button.addEventListener("click", () => startPolling(button.dataset.poll));
  window.addEventListener("hashchange", showView);
  window.addEventListener("resize", scheduleSensorRender);
  showView();
  renderBoard();
})();
