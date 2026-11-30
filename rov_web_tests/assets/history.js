(() => {
  "use strict";

  const timeFormat = new Intl.DateTimeFormat("zh-CN", { hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23" });
  const groups = {
    attitude: ["显示姿态", "rad", ["roll_rad", "pitch_rad", "yaw_rad"], ["横滚", "俯仰", "航向"], "imu_status"],
    depth: ["相对深度", "m", ["depth_m"], ["深度"], "depth_status"],
    pressure: ["绝对压力", "kPa", ["pressure_kpa"], ["压力"], "depth_status"],
    temperature: ["探头温度", "°C", ["temperature_c"], ["温度"], "depth_status"],
    range: ["超声距离", "mm", ["distance_mm"], ["距离"], "range_status"],
    accel: ["加速度", "m/s²", ["ax_m_s2", "ay_m_s2", "az_m_s2"], ["X", "Y", "Z"], "imu_status"],
    gyro: ["角速度", "rad/s", ["gx_rad_s", "gy_rad_s", "gz_rad_s"], ["X", "Y", "Z"], "imu_status"],
    mag: ["磁场原始计数", "count", ["mx_count", "my_count", "mz_count"], ["X", "Y", "Z"], "imu_status"],
    quat: ["IMU 原始四元数", "", ["qw", "qx", "qy", "qz"], ["W", "X", "Y", "Z"], "imu_status"],
  };
  const imuFields = ["accel", "gyro", "mag", "quat", "attitude"].flatMap((key) => groups[key][2]);
  const dataColumns = Object.values(groups).flatMap((group) => group[2]);
  const columns = [
    "time_utc", "received_utc", "link", "mode", "session", "source", "sequence", "board_ms",
    "imu_status", "imu_batch_query_status", "imu_age_ms", "imu_age_lower_bound", "depth_status", "depth_age_ms", "depth_age_lower_bound",
    "range_status", "range_age_ms", "range_age_lower_bound", "surface_kpa", "zeroed", "zero_state",
    ...dataColumns,
  ];
  const chunkSize = 256;
  const plotChunks = 64;
  const zeroStates = ["IDLE", "BUSY", "OK", "FAILED"];

  function assignFields(row, keys, values) {
    keys.forEach((key, i) => { row[key] = values?.[i] ?? null; });
  }

  // All CSV fields come from fixed enums, numeric readings and ISO dates.
  function csvChunk(rows) {
    return new Blob([rows.map((row) => {
      const data = { ...row, time_utc: new Date(row.time).toISOString(), received_utc: new Date(row.received).toISOString() };
      return columns.map((field) => data[field] ?? "").join(",") + "\r\n";
    }).join("")], { type: "text/csv;charset=utf-8" });
  }

  function makeStore() {
    return { session: 0, mode: "serial", streams: {}, count: 0, chunks: [], archive: [], latest: 0 };
  }

  function append(store, row) {
    let chunk = store.chunks.at(-1);
    if (!chunk || chunk.rows.length === chunkSize) {
      chunk = { rows: [], first: Infinity, last: -Infinity };
      store.chunks.push(chunk);
      if (store.chunks.length > plotChunks) store.archive.push(csvChunk(store.chunks.shift().rows));
    }
    chunk.first = Math.min(chunk.first, row.time);
    chunk.last = Math.max(chunk.last, row.time);
    chunk.rows.push(row);
    store.count++;
    store.latest = Math.max(store.latest, row.time);
  }

  function recordBatch(store, response, base) {
    const all = response.kind === "telemetry";
    const items = all ? response.frames : response.samples;
    const newest = items.at(-1);
    if (!newest) return;
    const deviceTime = (item) => all ? item.atMs : item.sampleMs;
    const endMs = deviceTime(newest);
    const endSeq = all ? newest.sequence : response.firstSequence + items.length - 1;
    const stream = store.streams[base.source] ??= { recent: new Map(), epoch: 0 };
    // Both counters are needed: packets may overlap, counters restart on board reset,
    // and the 32-bit device clock wraps even while the sequence keeps increasing.
    if (stream.recent.get(endSeq) === endMs) return;
    const deltaMs = (endMs - stream.ms) >>> 0;
    const restart = stream.seq !== undefined && (endSeq <= stream.seq || deltaMs >= 0x80000000);
    if (restart) {
      stream.seq = undefined;
      stream.recent.clear();
      stream.epoch++;
    }
    const endTime = stream.seq === undefined
      ? base.received - (all ? 0 : Math.max(0, response.age))
      : stream.time + deltaMs;
    items.forEach((item, index) => {
      const sequence = all ? item.sequence : response.firstSequence + index;
      if (stream.seq !== undefined && sequence <= stream.seq) return;
      const boardMs = deviceTime(item);
      const time = endTime - ((endMs - boardMs) >>> 0);
      const row = { ...base, time, board_ms: boardMs, sequence, epoch: stream.epoch };
      if (all) {
        const { attitude, depth, range } = item;
        for (const [name, reading] of [["imu", attitude], ["depth", depth], ["range", range]]) {
          row[name + "_status"] = reading.status;
          row[name + "_age_ms"] = reading.ageMs;
          row[name + "_age_lower_bound"] = reading.ageLowerBound;
        }
        assignFields(row, groups.attitude[2], attitude.angles);
        Object.assign(row, {
          depth_m: depth.depthM, pressure_kpa: depth.pressureKpa, temperature_c: depth.temperatureC,
          surface_kpa: depth.surfaceKpa, zeroed: depth.zeroed, zero_state: zeroStates[depth.zeroState],
          distance_mm: range.distanceMm,
        });
      } else {
        // The IMU ring contains valid samples even when the most recent acquisition failed.
        row.imu_status = 0;
        row.imu_batch_query_status = response.status;
        row.imu_age_ms = response.age + ((endMs - boardMs) >>> 0);
        assignFields(row, groups.attitude[2], item.angles);
      }
      append(store, row);
      stream.recent.set(sequence, boardMs);
    });
    while (stream.recent.size > 128) stream.recent.delete(stream.recent.keys().next().value);
    Object.assign(stream, { seq: endSeq, ms: endMs, time: endTime });
  }

  function recordSingle(store, response, base, detailsOnly) {
    const { sensor, status, age, values } = response;
    const row = { ...base, detailsOnly, time: age < 0 || status !== 0 ? base.received : base.received - age };
    row[sensor.toLowerCase() + "_status"] = status;
    row[sensor.toLowerCase() + "_age_ms"] = age < 0 ? null : age;
    if (sensor === "IMU") assignFields(row, imuFields, values);
    if (sensor === "DEPTH") {
      assignFields(row, ["pressure_kpa", "temperature_c", "depth_m"], values);
      Object.assign(row, { surface_kpa: response.surface, zeroed: response.zeroed, zero_state: response.zeroState });
    }
    if (sensor === "RANGE") row.distance_mm = values[0];
    append(store, row);
  }

  // Keep both ends of a plateau, so slow sensors retain their sample timing without
  // sending dozens of identical points through ECharts for every combined packet.
  function pushValue(line, at, value) {
    const last = line.at(-1);
    if (last && line.at(-2)?.[1] === value && last[1] === value) last[0] = at;
    else line.push([at, value]);
  }

  function linesFor(group, rows, displayAngles) {
    const [, , fields, , status] = group;
    const lines = fields.map(() => []);
    let previous = null;
    let gap = false;
    for (const row of rows) {
      if (row.detailsOnly && group === groups.attitude) continue;
      if (!Object.hasOwn(row, fields[0])) continue;
      if (row[status] !== 0 || !Number.isFinite(row[fields[0]])) {
        gap = true;
        continue;
      }
      if (previous) {
        const discontinuity = gap || previous.session !== row.session || row.time < previous.time
          || row.time - previous.time > 5000 || (previous.source === row.source && row.sequence !== undefined
            && (previous.sequence + 1 !== row.sequence || previous.epoch !== row.epoch));
        if (discontinuity) {
          for (const line of lines) line.push([row.time, null]);
        }
      }
      let angles;
      if (group === groups.attitude && row.orientation?.calibrated) {
        angles = displayAngles.get(row);
        if (!angles) {
          angles = row.orientation.angles([row.roll_rad, row.pitch_rad, row.yaw_rad]);
          displayAngles.set(row, angles);
        }
      }
      fields.forEach((field, i) => pushValue(lines[i], row.time, angles ? angles[i] : row[field]));
      previous = row;
      gap = false;
    }
    return lines;
  }

  function create(root) {
    root.innerHTML = `
      <div class="history-toolbar">
        <label class="field">数据链路<select data-history-link>
          <option value="RS485">RS485</option><option value="LORA">LoRa</option>
        </select></label>
        <label class="field">时间窗口<select data-history-seconds><option value="10">10 秒</option>
          <option value="30" selected>30 秒</option><option value="120">2 分钟</option></select></label>
        <div class="history-scrub">
          <label class="field">回看时间<input type="range" step="1" min="0" max="1" value="1"></label>
          <button class="button outline" type="button" data-history-live>回到最新</button>
        </div>
        <button class="button primary" type="button" data-export-csv title="导出原始传感器读数">导出 CSV</button>
      </div>
      <div class="history-footer"><p class="subtle"></p></div>
      <div class="history-grid">${Object.entries(groups).map(([key, [label, unit, , names]]) => `
        <section class="history-chart-card">
          <header><h3>${label}</h3><small>${unit}</small></header>
          <ul class="legend">${names.map((name, i) =>
            `<li><i style="--series:${ROVCharts.colors[i]}"></i>${name}</li>`).join("")}</ul>
          <div class="history-chart" data-history-chart="${key}" role="img" aria-label="${label}历史曲线"></div>
        </section>`).join("")}</div>`;
    const find = (s) => root.querySelector(s);
    const linkSelect = find("[data-history-link]"), windowLength = find("[data-history-seconds]");
    const slider = find("input"), live = find("[data-history-live]"), download = find("[data-export-csv]");
    const summary = find(".history-footer p");
    const charts = [...root.querySelectorAll("[data-history-chart]")];
    const onScreen = new Set(charts);
    const drawn = new Set();
    const stores = new Map();
    let displayAngles = new WeakMap();
    let commandLink = "RS485", active = commandLink, visible = false, request = 0, frozenTime = null;
    let previousDraw = -Infinity;
    let previousEnd = null;
    function getStore(id) {
      if (!stores.has(id)) stores.set(id, makeStore());
      return stores.get(id);
    }
    function redraw(now) {
      request = 0;
      if (!visible) return;
      // Coalesce bursts from the radio and cap the nine-chart board at 30 refreshes/s.
      if (now - previousDraw < 1000 / 30 - 1) {
        request = requestAnimationFrame(redraw);
        return;
      }
      previousDraw = now;
      const store = getStore(active);
      const start = store.chunks.length ? Math.min(...store.chunks.map((chunk) => chunk.first)) : 0;
      const end = frozenTime === null ? store.latest : Math.max(start, Math.min(store.latest, frozenTime));
      const firstSecond = Math.floor(start / 1000);
      slider.min = String(firstSecond);
      slider.max = String(Math.max(firstSecond + 1, Math.ceil(store.latest / 1000)));
      slider.value = frozenTime === null ? slider.max : String(Math.round(end / 1000));
      slider.disabled = store.count < 2;
      slider.setAttribute("aria-valuetext", store.count ? timeFormat.format(end) : "暂无记录");
      live.disabled = frozenTime === null;
      download.disabled = !store.count;
      summary.textContent = `${active === "LORA" ? "LoRa" : active} · ${store.count.toLocaleString("zh-CN")} 条记录`
        + (store.count ? ` · ${frozenTime === null ? "最新" : "回看"} ${timeFormat.format(end)}` : "")
        + (store.archive.length ? " · CSV 含全部记录" : "");
      if (frozenTime !== null && end === previousEnd) return;
      previousEnd = end;
      const windowStart = Math.max(end - Number(windowLength.value) * 1000, Math.min(start, end - 5000));
      const rows = [];
      for (const chunk of store.chunks) {
        if (chunk.last < windowStart || chunk.first > end) continue;
        for (const row of chunk.rows) {
          if (row.time >= windowStart && row.time <= end) rows.push(row);
        }
      }
      for (const host of charts) {
        if (drawn.has(host) && !onScreen.has(host)) continue;
        const group = groups[host.dataset.historyChart];
        ROVCharts.plot(host, group[3], group[1], linesFor(group, rows, displayAngles), windowStart, end);
        drawn.add(host);
      }
    }
    function invalidate() {
      if (visible && !request) request = requestAnimationFrame(redraw);
    }
    function chooseLink(id) {
      linkSelect.value = active = id;
      frozenTime = previousEnd = null;
      invalidate();
    }
    const visibility = new IntersectionObserver((entries) => {
      for (const entry of entries) {
        if (entry.isIntersecting) {
          onScreen.add(entry.target);
          previousEnd = null;
          invalidate();
        } else onScreen.delete(entry.target);
      }
    }, { rootMargin: "120px 0px" });
    charts.forEach((host) => visibility.observe(host));
    linkSelect.addEventListener("change", () => chooseLink(linkSelect.value));
    windowLength.addEventListener("change", () => { previousEnd = null; invalidate(); });
    slider.addEventListener("input", () => { frozenTime = Number(slider.value) * 1000; invalidate(); });
    live.addEventListener("click", () => { frozenTime = null; invalidate(); });
    download.addEventListener("click", () => {
      const store = getStore(active);
      if (!store.count) return;
      const file = new Blob(["\uFEFF", columns.join(",") + "\r\n", ...store.archive, ...store.chunks.map((chunk) => csvChunk(chunk.rows))],
        { type: "text/csv;charset=utf-8" });
      const url = URL.createObjectURL(file);
      const anchor = document.createElement("a");
      anchor.href = url;
      anchor.download = `ROV-${active}-${new Date().toISOString().replace(/[:.]/g, "-")}.csv`;
      document.body.append(anchor);
      anchor.click();
      anchor.remove();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    });
    return {
      beginSession(id, simulated, orientation) {
        const store = getStore(id);
        store.session++;
        store.mode = simulated ? "simulation" : "serial";
        store.orientation = orientation;
        store.streams = {};
      },
      refreshOrientation() {
        displayAngles = new WeakMap();
        previousEnd = null;
        invalidate();
      },
      record(id, response, detailsOnly = false) {
        if (response.kind !== "telemetry" && response.kind !== "sensor") return;
        const store = getStore(id);
        const base = { received: Date.now(), link: id, mode: store.mode, session: store.session,
          source: response.sensor || "ALL", orientation: store.orientation };
        const count = store.count;
        if (response.kind === "telemetry" || response.sensor === "IMU_BATCH") recordBatch(store, response, base);
        else recordSingle(store, response, base, detailsOnly);
        if (id === active && count !== store.count) invalidate();
      },
      setActive(id) {
        if (commandLink === id) return;
        commandLink = id;
        chooseLink(id);
      },
      setVisible(open) {
        visible = open;
        if (open) invalidate();
        else if (request) { cancelAnimationFrame(request); request = 0; }
      },
    };
  }

  globalThis.ROVHistory = { create };
})();
