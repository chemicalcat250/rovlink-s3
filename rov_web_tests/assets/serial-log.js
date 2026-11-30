(() => {
  "use strict";

  const capacity = 240;
  const chunkSize = 1024;
  const hex = Array.from({ length: 256 }, (_, n) => n.toString(16).padStart(2, "0").toUpperCase());
  const clock = new Intl.DateTimeFormat("zh-CN", {
    hour: "2-digit", minute: "2-digit", second: "2-digit", fractionalSecondDigits: 3, hourCycle: "h23",
  });

  function formatBytes(bytes) {
    const printable = bytes.every((n) => (n >= 32 && n <= 126) || n === 9 || n === 10 || n === 13);
    if (printable) {
      const text = String.fromCharCode(...bytes).replace(/\\/g, "\\\\")
        .replace(/\r/g, "\\r").replace(/\n/g, "\\n").replace(/\t/g, "\\t");
      return "ASCII " + bytes.length + " B · " + text;
    }
    return "HEX " + bytes.length + " B · " + Array.from(bytes, (n) => hex[n]).join(" ");
  }

  function rowElement(row, sequence) {
    const element = document.createElement("div");
    element.className = "log-entry";
    element.dataset.direction = row.direction;
    element.dataset.sequence = sequence;
    const time = document.createElement("time");
    time.dateTime = new Date(row.time).toISOString();
    time.textContent = clock.format(row.time);
    element.append(time);
    const message = typeof row.payload === "string" ? row.payload : formatBytes(row.payload);
    for (const [css, text] of [["log-link", ROVProtocol.links[row.id].label], ["log-direction", row.direction], ["log-message", message]]) {
      const span = document.createElement("span");
      span.className = css;
      span.textContent = text;
      element.append(span);
    }
    return element;
  }

  function create(list) {
    const rows = new Array(capacity);
    let next = 0;
    let first = 0;
    let rendered = 0;
    let frame = null;
    let visible = false;

    function render() {
      frame = null;
      if (!visible) return;
      const atEnd = list.scrollHeight - list.scrollTop - list.clientHeight < 25;
      if (first === next) {
        const empty = document.createElement("p");
        empty.className = "empty-log";
        empty.textContent = "等待串口数据";
        list.replaceChildren(empty);
        return;
      }
      while (list.firstElementChild) {
        const sequence = list.firstElementChild.dataset.sequence;
        if (sequence !== undefined && Number(sequence) >= first) break;
        list.firstElementChild.remove();
      }
      const fragment = document.createDocumentFragment();
      for (let i = Math.max(rendered, first); i < next; i++) fragment.append(rowElement(rows[i % capacity], i));
      list.append(fragment);
      rendered = next;
      if (atEnd) list.scrollTop = list.scrollHeight;
    }

    function schedule() {
      if (visible && frame === null) frame = requestAnimationFrame(render);
    }

    function append(id, direction, payload) {
      const time = Date.now();
      function store(part) {
        rows[next++ % capacity] = { time, id, direction, payload: part };
        first = Math.max(first, next - capacity);
      }
      if (typeof payload === "string") {
        store(payload);
      } else {
        for (let i = 0; i < payload.length; i += chunkSize) store(payload.slice(i, i + chunkSize));
      }
      schedule();
    }

    function clear() {
      rows.fill(undefined);
      first = rendered = next;
      schedule();
    }

    function setVisible(open) {
      visible = open;
      if (open) schedule();
      else if (frame !== null) {
        cancelAnimationFrame(frame);
        frame = null;
      }
    }

    return { append, clear, setVisible };
  }

  globalThis.ROVSerialLog = { create };
})();
