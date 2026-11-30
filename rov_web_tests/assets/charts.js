(() => {
  "use strict";

  const colors = ["#087d7d", "#5466c5", "#b56324", "#945384"];
  const instances = new WeakMap();
  const time = new Intl.DateTimeFormat("zh-CN", {
    hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23",
  });
  const axisText = { color: "#577068", fontSize: 10, hideOverlap: true };
  const numberLabel = (value) => Number(value.toPrecision(5)).toString();

  const resize = new ResizeObserver((entries) => {
    for (const { target, contentRect } of entries) {
      const chart = instances.get(target)?.chart;
      if (chart && contentRect.width && contentRect.height
          && (Math.round(contentRect.width) !== chart.getWidth() || Math.round(contentRect.height) !== chart.getHeight())) {
        chart.resize({ silent: true });
      }
    }
  });

  function tooltip(items, unit) {
    const lines = [time.format(items[0].value[0])];
    for (const item of items) {
      const value = item.value[1];
      if (Number.isFinite(value)) lines.push(`${item.seriesName}  ${numberLabel(value)} ${unit}`.trim());
    }
    return lines.join("\n");
  }

  function options(names, unit, emptyText) {
    return {
      animation: false, color: colors, textStyle: { fontFamily: '"Microsoft YaHei UI", sans-serif' },
      grid: { left: 54, top: 24, right: 14, bottom: 26 },
      tooltip: {
        trigger: "axis", confine: true, renderMode: "richText", transitionDuration: 0,
        axisPointer: { type: "line", animation: false },
        formatter: (items) => items.length ? tooltip(items, unit) : "",
      },
      xAxis: {
        type: "time", splitNumber: 3, axisTick: { show: false },
        axisLine: { lineStyle: { color: "#cbdcd6" } },
        axisLabel: { ...axisText, formatter: (value) => time.format(value) },
      },
      yAxis: {
        type: "value", scale: true, splitNumber: 3, name: unit, nameGap: 7,
        nameTextStyle: { color: axisText.color, align: "right", fontSize: 10 },
        axisLabel: { ...axisText, formatter: numberLabel },
        splitLine: { lineStyle: { color: "#e2eae6" } },
      },
      graphic: [{
        id: "empty", type: "text", left: "center", top: "middle", silent: true,
        style: { text: emptyText, fill: "#657872", font: '12px "Microsoft YaHei UI", sans-serif' },
      }],
      series: names.map((name) => ({
        name, type: "line", symbol: "circle", symbolSize: 4, showSymbol: false,
        connectNulls: false, clip: true, lineStyle: { width: 1.7 }, emphasis: { disabled: true },
      })),
    };
  }

  function plot(host, names, unit, data, start, end, emptyText = "当前时段暂无有效数据") {
    if (!host.clientWidth || !host.clientHeight) return;
    if (!globalThis.echarts) {
      host.textContent = "ECharts 加载失败，请重新打开页面。";
      return;
    }
    let state = instances.get(host);
    if (!state) {
      host.replaceChildren();
      const chart = echarts.init(host, null, { renderer: "canvas", useDirtyRect: true });
      state = { chart, hasData: null };
      instances.set(host, state);
      resize.observe(host);
    }
    const hasData = data.some((line) => line.length > 0);
    if (!hasData && state.hasData === false) return;
    const update = {
      xAxis: { min: start, max: end, axisLabel: { show: hasData } },
      yAxis: { axisLabel: { show: hasData } },
      graphic: [{ id: "empty", invisible: hasData }],
      series: data.map((line) => ({
        data: line, showSymbol: line.length <= 16,
        // Preserve explicit fault gaps. Continuous dense runs can use ECharts' pixel sampling.
        sampling: line.length > host.clientWidth * 2 && !line.some((point) => point[1] === null) ? "minmax" : "none",
      })),
    };
    if (state.hasData === null) {
      const setup = options(names, unit, emptyText);
      setup.xAxis.min = start;
      setup.xAxis.max = end;
      setup.xAxis.axisLabel.show = setup.yAxis.axisLabel.show = hasData;
      setup.graphic[0].invisible = hasData;
      setup.series.forEach((series, i) => Object.assign(series, update.series[i]));
      state.chart.setOption(setup, { lazyUpdate: true, silent: true });
    } else {
      state.chart.setOption(update, { lazyUpdate: true, silent: true });
    }
    state.hasData = hasData;
  }

  function drawTrend(host, points, config, orientation) {
    const end = points.at(-1)?.time ?? Date.now();
    const start = Math.min(points[0]?.time ?? end, end - 5000);
    const names = config.traces.map((trace) => trace.label);
    const readings = orientation?.calibrated
      ? points.map(({ time, values }) => ({ time, values: orientation.angles(values) })) : points;
    const lines = config.traces.map(({ index }) => readings.map((point) => [point.time, point.values[index]]));
    plot(host, names, config.unit, lines, start, end, "等待传感器读数");
  }

  globalThis.ROVCharts = { colors, plot, drawTrend };
})();
