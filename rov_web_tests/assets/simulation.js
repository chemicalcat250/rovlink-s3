(() => {
  "use strict";
  const { motorIds, imuSampleBytes, imuBatchCapacity } = globalThis.ROVProtocol;
  const { encodeDemo, maxRecords } = globalThis.ROVTelemetry;

  function simulatedImu(sampleMs) {
    const t = sampleMs / 1000;
    const yaw = Math.sin(t / 2) * 0.8;
    return [
      Math.sin(t) * 0.18, Math.cos(t) * 0.12, 9.81, 0.01, 0.02, Math.cos(t / 2) * 0.4,
      15, -36, 22, Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2),
      Math.sin(t / 2) * 0.12, Math.cos(t / 2) * 0.08, yaw,
    ];
  }

  class DemoBoard {
    constructor() {
      this.motors = Object.fromEntries(motorIds.map((id) => [id, { enabled: false, duty: 0, direction: "F" }]));
      this.owner = "NONE";
      this.estop = false;
      this.gain = 100;
      this.started = Date.now();
      this.surface = 101.325;
      this.zeroed = false;
      this.zeroState = "IDLE";
      this.zeroAt = 0;
      this.samples = {};
      this.fault = "NONE";
      this.imuHistory = [];
      this.imuTick = -1;
      this.imuSequence = 0;
      this.combinedLastGood = {};
    }

    stop() {
      Object.values(this.motors).forEach((motor) => { motor.enabled = false; });
      this.owner = "NONE";
    }

    authorize(link) {
      if (this.estop) return "ERR,ESTOP_ACTIVE";
      if (this.owner !== "NONE" && this.owner !== link) return "ERR,BUSY";
      this.owner = link;
      return "";
    }

    releaseIfStopped() {
      if (Object.values(this.motors).every((motor) => !motor.enabled)) this.owner = "NONE";
    }

    setSigned(id, value) {
      const motor = this.motors[id];
      motor.enabled = value !== 0;
      if (motor.enabled) {
        motor.direction = value > 0 ? "F" : "R";
        motor.duty = Math.abs(value);
      }
    }

    motor(link, name, action, text, count) {
      const motor = this.motors[name];
      if (action === "OFF" && count === 2) {
        if (this.owner !== "NONE" && this.owner !== link) return "ERR,BUSY";
        motor.enabled = false;
        this.releaseIfStopped();
        return `OK,${name},OFF`;
      }
      if (action === "ON" && count === 2) {
        const error = this.authorize(link);
        if (error) return error;
        motor.enabled = true;
        return `OK,${name},ON`;
      }
      if (action === "DIR") {
        if (count !== 3 || !["F", "R"].includes(text)) return "ERR,BAD_DIRECTION";
        const error = this.authorize(link);
        if (error) return error;
        if (motor.direction !== text) motor.enabled = false;
        motor.direction = text;
        return `OK,${name},DIRECTION,${text}`;
      }
      if (action === "SPD") {
        if (count !== 3 || !/^\d+$/.test(text)) return "ERR,BAD_SPEED";
        const duty = Number(text);
        if (duty > 255) return "ERR,SPEED_RANGE";
        const error = this.authorize(link);
        if (error) return error;
        motor.duty = duty;
        return `OK,${name},SPEED,${duty}`;
      }
      return "ERR,BAD_COMMAND";
    }

    move(link, action, args) {
      if (action === "STOP") {
        if (args.length) return "ERR,BAD_MOTION_COMMAND";
        this.stop();
        return "OK,MOTION,STOP";
      }
      const single = ["FWD", "BACK", "UP", "DOWN"].includes(action);
      const mixed = action === "MIX";
      if (!single && !mixed && !["LEFT", "RIGHT"].includes(action)) return "ERR,UNKNOWN_MOTION";
      if (args.length !== (single ? 1 : 2)) return mixed ? "ERR,BAD_MIX_COMMAND" : "ERR,BAD_MOTION_COMMAND";
      const numberPattern = mixed ? /^-?\d+$/ : /^\d+$/;
      if (args.some((value) => !numberPattern.test(value))) return "ERR,BAD_SPEED";
      const values = args.map(Number);
      if (values.some((value) => Math.abs(value) > 255)) return "ERR,SPEED_RANGE";
      const error = this.authorize(link);
      if (error) return error;
      const [a, b] = values;
      if (mixed) {
        const yaw = Math.trunc(b * this.gain / 100);
        const scale = Math.max(255, Math.abs(a - yaw), Math.abs(a + yaw));
        this.setSigned("M2", 0);
        this.setSigned("M1", Math.trunc((a - yaw) * 255 / scale));
        this.setSigned("M4", Math.trunc((a + yaw) * 255 / scale));
      } else {
        const outputs = {
          FWD: [a, 0, a], BACK: [-a, 0, -a], UP: [0, a, 0], DOWN: [0, -a, 0],
          LEFT: [-a, 0, b], RIGHT: [a, 0, -b],
        };
        outputs[action].forEach((duty, index) => this.setSigned(motorIds[index], duty));
      }
      this.releaseIfStopped();
      return ["OK", "MOTION", action, ...values].join(",");
    }

    pressureAt(time) {
      return 104.9 + 1.5 * Math.sin((time - this.started) / 4500);
    }

    updateZero(now) {
      if (this.zeroState !== "BUSY") return;
      if (this.fault === "DEPTH") {
        this.zeroState = "FAILED";
      } else if (now >= this.zeroAt) {
        this.surface = Array.from({ length: 8 }, (_, i) => this.pressureAt(this.zeroAt - 200 * i))
          .reduce((sum, sample) => sum + sample, 0) / 8;
        this.zeroed = true;
        this.zeroState = "OK";
      }
    }

    setFault(fault) {
      this.updateImu(Date.now());
      this.fault = fault;
    }

    updateImu(now) {
      const tick = Math.max(0, Math.floor((now - this.started) * 30 / 1000));
      if (tick <= this.imuTick) return;
      const next = this.imuTick + 1;
      this.imuTick = tick;
      if (this.fault === "IMU") return;
      const from = Math.max(next, tick - imuBatchCapacity + 1);
      this.imuSequence += from - next;
      for (let i = from; i <= tick; i++) {
        const sampleMs = Math.floor(i * 1000 / 30);
        const values = simulatedImu(sampleMs);
        this.imuHistory.push({ sequence: ++this.imuSequence, sampleMs, values });
      }
      this.imuHistory.splice(0, Math.max(0, this.imuHistory.length - imuBatchCapacity));
      const latest = this.imuHistory.at(-1);
      this.samples.IMU = { time: this.started + latest.sampleMs, values: latest.values.map((v) => v.toFixed(4)) };
    }

    imuBatch(after, now) {
      const status = this.fault === "IMU" ? 2 : 0;
      const latest = this.imuHistory.at(-1);
      const samples = this.imuHistory.filter(({ sequence }) => sequence > after || after > this.imuSequence);
      const buffer = new DataView(new ArrayBuffer(samples.length * imuSampleBytes));
      samples.forEach(({ sampleMs, values }, i) => {
        const offset = i * imuSampleBytes;
        buffer.setUint32(offset, sampleMs, true);
        values.slice(13, 16).forEach((angle, axis) => buffer.setInt16(offset + 4 + 2 * axis, Math.round(1000 * angle), true));
      });
      const encoded = btoa(String.fromCharCode(...new Uint8Array(buffer.buffer)));
      const age = latest ? now - this.started - latest.sampleMs : -1;
      return ["SENS", "IMU_BATCH", status, age, samples[0]?.sequence ?? 0, encoded].join(",");
    }

    combined(after, now) {
      const newest = Math.floor((now - this.started) * 30 / 1000) + 1;
      const start = Math.max(1, newest - maxRecords + 1, after <= newest ? after + 1 : 0);
      const frames = [];
      const zeroState = ["IDLE", "BUSY", "OK", "FAILED"].indexOf(this.zeroState);
      for (let sequence = start; sequence <= newest; sequence++) {
        const atMs = Math.ceil((sequence - 1) * 1000 / 30);
        const depthMs = Math.floor(atMs / 200) * 200;
        const rangeMs = Math.floor(atMs / 500) * 500;
        const values = {
          IMU: { sampleMs: atMs, status: 0, angles: simulatedImu(atMs).slice(13, 16) },
          DEPTH: { sampleMs: depthMs, status: 0, pressureKpa: this.pressureAt(this.started + depthMs),
            temperatureC: 20.2 + Math.sin(depthMs / 5000) * 0.6 },
          RANGE: { sampleMs: rangeMs, status: 0, distanceMm: Math.round(680 + Math.sin(rangeMs / 3000) * 160) },
        };
        for (const [kind, code] of [["IMU", 2], ["DEPTH", 3], ["RANGE", 5]]) {
          if (this.fault === kind) {
            const last = this.combinedLastGood[kind];
            values[kind] = { ...(last && last.sampleMs <= atMs ? last : { sampleMs: null }), status: code };
          } else if (!this.combinedLastGood[kind] || values[kind].sampleMs >= this.combinedLastGood[kind].sampleMs) {
            this.combinedLastGood[kind] = values[kind];
          }
        }
        frames.push({ sequence, atMs, attitude: values.IMU, range: values.RANGE,
          depth: { ...values.DEPTH, surfaceKpa: this.surface, zeroed: this.zeroed, zeroState } });
      }
      return encodeDemo(frames);
    }

    sensor(sensor, now) {
      const faults = { IMU: 2, DEPTH: 3, RANGE: 5 };
      if (!Object.hasOwn(faults, sensor)) return "ERR,UNKNOWN_SENSOR";
      const status = this.fault === sensor ? faults[sensor] : 0;
      const t = (now - this.started) / 1000;
      if (status === 0) {
        if (sensor === "DEPTH") {
          this.samples.DEPTH = { time: now - 45, values: [
            this.pressureAt(now), 20.2 + Math.sin(t / 5) * 0.6,
          ] };
        } else if (sensor === "RANGE") {
          this.samples.RANGE = { time: now - 22, values: [Math.round(680 + Math.sin(t / 3) * 160)] };
        }
      }
      const sample = this.samples[sensor];
      const missing = { IMU: 16, DEPTH: 3, RANGE: 1 };
      let values = sample ? sample.values : Array(missing[sensor]).fill("");
      if (sensor === "DEPTH") {
        if (sample) {
          const [pressure, temperature] = sample.values;
          values = [pressure.toFixed(3), temperature.toFixed(2), ((pressure - this.surface) / 9.80665).toFixed(3)];
        }
        values = [...values, this.surface.toFixed(3), Number(this.zeroed), this.zeroState];
      }
      return ["SENS", sensor, status, sample ? now - sample.time : -1, ...values].join(",");
    }

    reply(link, command) {
      const now = Date.now();
      this.updateImu(now);
      this.updateZero(now);
      const words = command.split(",");
      const [name, action, value] = words;
      if (words.some((word) => !word) || words.length > 4) return "ERR,BAD_COMMAND";
      if (command === "HELLO") return "ACK,HELLO";
      if (command === "PING") return "PONG";
      if (command === "LINK") return `LINK,${this.owner},READY`;
      if (command === "STATUS") {
        const motors = motorIds.map((id) => {
          const motor = this.motors[id];
          return `${id},${motor.enabled && motor.duty ? "ON" : "OFF"},${motor.duty},${motor.direction}`;
        });
        return `STATUS,${motors.join(";")};ESTOP,${Number(this.estop)}`;
      }
      if (command === "ESTOP" || command === "RESET") {
        this.stop();
        this.estop = command === "ESTOP";
        return `OK,${command}`;
      }
      if (command === "ZERO,DEPTH" || command === "z" || command === "Z") {
        if (this.zeroState === "BUSY") return "ERR,ZERO_BUSY";
        this.zeroState = "BUSY";
        this.zeroAt = now + 1600;
        return "OK,ZERO,DEPTH,STARTED";
      }
      if (name === "SENS" && words.length === 2) return this.sensor(action, now);
      if (name === "SENS" && action === "ALL" && words.length === 3) {
        return /^\d{1,10}$/.test(value) && Number(value) <= 0xFFFFFFFF
          ? this.combined(Number(value), now) : "ERR,BAD_COMMAND";
      }
      if (name === "SENS" && action === "IMU_BATCH" && words.length === 3) {
        return /^\d{1,10}$/.test(value) && Number(value) <= 0xFFFFFFFF
          ? this.imuBatch(Number(value), now) : "ERR,BAD_COMMAND";
      }
      if (name === "MOVE") return this.move(link, action, words.slice(2));
      if (name === "MIXCFG") {
        if (words.length !== 2 || !/^\d+$/.test(action)) return "ERR,BAD_MIX_GAIN";
        if (Number(action) > 200) return "ERR,GAIN_RANGE";
        const error = this.authorize(link);
        if (error) return error;
        this.gain = Number(action);
        return `OK,MIXCFG,${this.gain}`;
      }
      if (motorIds.includes(name)) return this.motor(link, name, action, value, words.length);
      return "ERR,UNKNOWN_COMMAND";
    }
  }

  class DemoEndpoint {
    constructor(board, link) {
      this.board = board;
      this.link = link;
      this.timers = new Set();
      this.encoder = new TextEncoder();
      this.replies = new globalThis.ROVTransport.ReplyFramer(
        (line) => this.onLine(line),
        (packet) => this.onPacket(packet),
        (notice) => this.onNotice(notice),
      );
    }

    send(command) {
      this.onBytes("TX", this.encoder.encode(command + "\n"));
      const response = this.board.reply(this.link, command);
      const timer = setTimeout(() => {
        this.timers.delete(timer);
        const bytes = typeof response === "string" ? this.encoder.encode(response + "\n") : response;
        this.onBytes("RX", bytes);
        this.replies.push(bytes);
      }, this.link === "RS485" ? 45 : 260);
      this.timers.add(timer);
    }

    async close() {
      this.timers.forEach(clearTimeout);
      this.timers.clear();
    }
  }

  globalThis.ROVSimulation = { DemoBoard, DemoEndpoint };
})();
