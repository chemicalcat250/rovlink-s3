(() => {
  "use strict";
  const { links, commandText, parseReply, matchesReply, LineBuffer } = globalThis.ROVProtocol;
  const { marker, wireLimit, decode } = globalThis.ROVTelemetry;

  class ReplyFramer {
    constructor(onLine, onPacket, onNotice) {
      this.lines = new LineBuffer(onLine, () => onNotice("已丢弃超过 1024 字节的回包行"));
      this.onPacket = onPacket;
      this.onNotice = onNotice;
      this.bytes = new Uint8Array(wireLimit - 3);
      this.used = 0;
      this.mode = "text";
    }

    push(chunk) {
      let text = "";
      for (const value of chunk) {
        if (this.mode === "binary") {
          if (value === 0) {
            if (this.used <= this.bytes.length) this.onPacket(this.bytes.subarray(0, this.used));
            else this.onNotice("已丢弃过长的二进制遥测帧");
            this.used = 0;
            this.mode = "marker";
          } else if (this.used < this.bytes.length) {
            this.bytes[this.used++] = value;
          } else {
            this.used = this.bytes.length + 1;
          }
        } else if (value === 0) {
          this.mode = "marker";
        } else if (this.mode === "marker" && value === marker) {
          this.lines.push(text);
          this.lines.reset();
          text = "";
          this.mode = "binary";
        } else {
          this.mode = "text";
          text += String.fromCharCode(value);
        }
      }
      this.lines.push(text);
    }
  }

  class Channel {
    constructor(id, callbacks) {
      this.id = id;
      this.callbacks = callbacks;
      this.endpoint = null;
      this.normal = null;
      this.urgent = null;
    }
    get connected() { return this.endpoint !== null; }

    attach(endpoint) {
      this.endpoint = endpoint;
      endpoint.onBytes = (direction, bytes) => {
        if (this.endpoint === endpoint) this.callbacks.log(this.id, direction, bytes);
      };
      endpoint.onLine = (line) => {
        if (this.endpoint === endpoint) this.receive(line);
      };
      endpoint.onPacket = (packet) => {
        if (this.endpoint === endpoint) this.receivePacket(packet);
      };
      endpoint.onNotice = (message) => this.callbacks.log(this.id, "SYS", message);
      endpoint.onLost = (error) => {
        if (this.endpoint === endpoint) void this.disconnect(error.message);
      };
      this.callbacks.changed(this.id);
    }

    async disconnect(reason = "串口已断开") {
      const endpoint = this.endpoint;
      if (!endpoint) return;
      this.endpoint = null;
      this.settle("normal", new Error(reason));
      this.settle("urgent", new Error(reason));
      this.callbacks.closed(this.id, reason);
      try {
        await endpoint.close();
      } catch (error) {
        this.callbacks.log(this.id, "SYS", error.message);
      }
    }

    cancelNormal() {
      const error = new Error("本次操作已取消");
      error.name = "AbortError";
      this.settle("normal", error);
    }

    request(input, priority = false) {
      const line = commandText(input);
      if (!this.endpoint) throw new Error(`${links[this.id].label} 尚未连接`);
      if (priority ? this.urgent : (this.normal || this.urgent)) {
        throw new Error("串口正在等待上一条指令回包");
      }
      if (priority) this.cancelNormal();
      const slot = priority ? "urgent" : "normal";
      const endpoint = this.endpoint;
      return new Promise((resolve, reject) => {
        const request = { line, resolve, reject };
        this[slot] = request;
        request.timer = setTimeout(() => {
          const error = new Error(`${line} 回包超时`);
          error.name = "TimeoutError";
          this.settle(slot, error);
        }, links[this.id].timeoutMs);
        Promise.resolve().then(() => {
          if (this.endpoint !== endpoint || this[slot] !== request) return;
          return endpoint.send(line);
        }).catch((error) => {
          if (this[slot] === request) this.settle(slot, error);
        });
      });
    }

    receive(line) {
      const response = parseReply(line);
      if (this.urgent && matchesReply(this.urgent.line, response, true)) {
        this.settle("urgent", null, response);
      } else if (this.normal && matchesReply(this.normal.line, response)) {
        this.settle("normal", null, response);
      }
    }

    receivePacket(packet) {
      const waiting = this.normal?.line.startsWith("SENS,ALL,");
      try {
        const response = decode(packet);
        if (waiting) this.settle("normal", null, response);
      } catch (error) {
        error.name = "TelemetryFrameError";
        this.callbacks.log(this.id, "SYS", `已丢弃遥测帧 · ${error.message}`);
        if (waiting) this.settle("normal", error);
      }
    }

    settle(slot, error, response) {
      const request = this[slot];
      if (!request) return;
      this[slot] = null;
      clearTimeout(request.timer);
      if (error) request.reject(error);
      else request.resolve(response);
    }
  }

  class WebSerialEndpoint {
    constructor(port) {
      this.port = port;
      this.closing = false;
      this.encoder = new TextEncoder();
      this.replies = new ReplyFramer(
        (line) => this.onLine(line),
        (packet) => this.onPacket(packet),
        (notice) => this.onNotice(notice),
      );
      this.handleDisconnect = () => this.onLost(new Error("串口设备已移除"));
    }

    async open(baud) {
      await this.port.open({ baudRate: baud, dataBits: 8, stopBits: 1, parity: "none", flowControl: "none", bufferSize: 4096 });
      try {
        this.reader = this.port.readable.getReader();
        this.writer = this.port.writable.getWriter();
      } catch (error) {
        this.reader?.releaseLock();
        await this.port.close();
        throw error;
      }
    }

    start() {
      this.port.addEventListener("disconnect", this.handleDisconnect);
      this.reading = this.readLoop();
    }

    async readLoop() {
      const reader = this.reader;
      let failure = new Error("串口接收流已关闭");
      try {
        while (!this.closing) {
          const { value, done } = await reader.read();
          if (done) break;
          this.onBytes("RX", value);
          this.replies.push(value);
        }
      } catch (error) {
        failure = error;
      } finally {
        this.reader = null;
        reader.releaseLock();
      }
      if (!this.closing) this.onLost(failure);
    }

    async send(line) {
      const bytes = this.encoder.encode(line + "\n");
      await this.writer.write(bytes);
      this.onBytes("TX", bytes);
    }

    async close() {
      this.closing = true;
      this.port.removeEventListener("disconnect", this.handleDisconnect);
      await Promise.allSettled([this.reader?.cancel(), this.writer?.abort(), this.reading]);
      this.writer?.releaseLock();
      await this.port.close();
    }
  }

  globalThis.ROVTransport = { Channel, WebSerialEndpoint, ReplyFramer };
})();
