(() => {
  "use strict";

  const links = {
    RS485: { label: "RS485", baud: 115200, timeoutMs: 1200 },
    LORA: { label: "LoRa", baud: 115200, timeoutMs: 3500 },
  };
  const motorIds = ["M1", "M2", "M4"];
  const sensorStatus = [
    "正常", "参数错误", "通信失败或超时", "校验失败", "等待首次采集", "数据无效",
  ];
  const errors = {
    BUSY: "另一条链路持有控制权",
    ESTOP_ACTIVE: "急停已锁定，复位后可启动",
    PWM_FAULT: "PWM 初始化故障",
    BAD_COMMAND: "命令格式有误",
    UNKNOWN_COMMAND: "固件无法识别该命令",
    UNKNOWN_MOTION: "固件无法识别该运动指令",
    UNKNOWN_SENSOR: "固件无法识别该传感器",
    BAD_FRAME: "串口帧含有非法字符",
    FRAME_TOO_LONG: "命令超过 127 字节",
    BAD_SPEED: "速度应为整数",
    SPEED_RANGE: "速度超出指令范围",
    BAD_DIRECTION: "方向应为 F 或 R",
    BAD_MIX_GAIN: "混控增益格式有误",
    GAIN_RANGE: "转向增益应为 0～200%",
    BAD_MIX_COMMAND: "混控指令参数数量有误",
    BAD_MOTION_COMMAND: "运动指令参数数量有误",
    DEPTH_UNAVAILABLE: "水深采集任务不可用",
    ZERO_BUSY: "水面归零正在进行",
  };
  const sensorFields = { IMU: 20, IMU_BATCH: 6, DEPTH: 10, RANGE: 5 };
  const imuSampleBytes = 10;
  const imuBatchCapacity = 14;

  function parseImuBatch(fields, status, age, raw) {
    const [, sensor, , , sequenceText, encoded] = fields;
    if (!/^\d{1,10}$/.test(sequenceText) || encoded.length > 188) return null;
    const firstSequence = Number(sequenceText);
    if (firstSequence > 0xFFFFFFFF) return null;
    if (encoded === "") {
      return firstSequence === 0 ? { kind: "sensor", sensor, status, age, firstSequence, samples: [], raw } : null;
    }
    if (firstSequence === 0 || age < 0 || encoded.length % 4 !== 0 || !/^[A-Za-z0-9+/]+={0,2}$/.test(encoded)) return null;
    let bytes;
    try {
      bytes = Uint8Array.from(atob(encoded), (char) => char.charCodeAt(0));
    } catch {
      return null;
    }
    const count = bytes.length / imuSampleBytes;
    if (!Number.isInteger(count) || count < 1 || count > imuBatchCapacity || firstSequence + count - 1 > 0xFFFFFFFF) return null;
    const data = new DataView(bytes.buffer);
    const samples = Array.from({ length: count }, (_, index) => {
      const offset = index * imuSampleBytes;
      return {
        sampleMs: data.getUint32(offset, true),
        angles: [4, 6, 8].map((axis) => data.getInt16(offset + axis, true) / 1000),
      };
    });
    return { kind: "sensor", sensor, status, age, firstSequence, samples, raw };
  }

  function commandText(input) {
    const line = input.replace(/^[ \t]+|[ \t]+$/g, "");
    if (!line || line.length > 127 || !/^[\x20-\x7E]+$/.test(line)) {
      throw new Error("请输入一条 1～127 字节的 ASCII 命令");
    }
    return line;
  }

  function parseReply(line) {
    const fields = line.split(",");
    if (fields[0] === "ERR" && fields[1]) {
      return { kind: "error", code: fields[1], text: errors[fields[1]] || fields[1], raw: line };
    }
    if (fields[0] === "STATUS") {
      const pattern = /^STATUS,M1,(ON|OFF),(\d{1,3}),([FR]);M2,(ON|OFF),(\d{1,3}),([FR]);M4,(ON|OFF),(\d{1,3}),([FR]);ESTOP,([01])$/;
      const match = pattern.exec(line);
      if (!match) return null;
      const motors = [1, 4, 7].map((i) => ({
        running: match[i] === "ON",
        duty: Number(match[i + 1]),
        direction: match[i + 2],
      }));
      if (motors.some(({ duty }) => duty > 255)) return null;
      return { kind: "status", motors, estop: match[10] === "1", raw: line };
    }
    if (fields[0] === "LINK") {
      const [, owner, pwm] = fields;
      if (fields.length !== 3 || !["NONE", "RS485", "LORA"].includes(owner)
          || !["READY", "PWM_FAULT"].includes(pwm)) return null;
      return { kind: "link", owner, pwm, raw: line };
    }
    if (fields[0] === "SENS") {
      const [, sensor, statusText, ageText] = fields;
      if (fields.length !== sensorFields[sensor] || !/^[0-5]$/.test(statusText)
          || !/^(?:-1|\d+)$/.test(ageText)) return null;
      const age = Number(ageText);
      if (!Number.isSafeInteger(age) || age > 0xFFFFFFFF) return null;
      if (sensor === "IMU_BATCH") return parseImuBatch(fields, Number(statusText), age, line);
      const valueFields = sensor === "DEPTH" ? fields.slice(4, 7) : fields.slice(4);
      const values = valueFields.map((value) => value === "" ? null : Number(value));
      if (age === -1 ? values.some((value) => value !== null)
        : values.some((value, index) => !/^[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[-+]?\d+)?$/i.test(valueFields[index])
          || !Number.isFinite(value))) return null;
      const reply = { kind: "sensor", sensor, status: Number(statusText), age, values, raw: line };
      if (sensor === "DEPTH") {
        const [, , , , , , , surface, zeroed, zeroState] = fields;
        if (!/^[-+]?\d+(?:\.\d+)?$/.test(surface) || !Number.isFinite(Number(surface))
          || !["0", "1"].includes(zeroed) || !["IDLE", "BUSY", "OK", "FAILED"].includes(zeroState)) return null;
        reply.surface = Number(surface);
        reply.zeroed = zeroed === "1";
        reply.zeroState = zeroState;
      }
      return reply;
    }
    if (line === "PONG" || line === "ACK,HELLO" || /^OK,[A-Z0-9]/.test(line)) {
      return { kind: "ack", raw: line };
    }
    return null;
  }

  function matchesReply(command, response, urgent = false) {
    if (!response) return false;
    if (response.kind === "error") return !urgent;
    const [name, action] = command.split(",");
    const exact = {
      HELLO: "ACK,HELLO", PING: "PONG", ESTOP: "OK,ESTOP", RESET: "OK,RESET",
      ZERO: "OK,ZERO,DEPTH,STARTED", z: "OK,ZERO,DEPTH,STARTED", Z: "OK,ZERO,DEPTH,STARTED",
    };
    if (Object.hasOwn(exact, name)) return response.raw === exact[name];
    if (name === "STATUS") return response.kind === "status";
    if (name === "LINK") return response.kind === "link";
    if (name === "SENS") return response.kind === "sensor" && response.sensor === action;
    if (command === "MOVE,STOP") return response.raw === "OK,MOTION,STOP";
    // Echoed fields distinguish replies for different duties, directions and moves.
    if (name === "MOVE" || name === "MIXCFG" || motorIds.includes(name)) {
      const words = command.split(",");
      if (name === "MOVE") {
        const numeric = words.slice(2).map(Number);
        return response.raw === ["OK", "MOTION", action, ...numeric].join(",");
      }
      if (name === "MIXCFG") return response.raw === `OK,MIXCFG,${Number(action)}`;
      const value = words[2];
      if (action === "SPD") return response.raw === `OK,${name},SPEED,${Number(value)}`;
      if (action === "DIR") return response.raw === `OK,${name},DIRECTION,${value}`;
      return response.raw === `OK,${name},${action}`;
    }
    return response.kind === "ack" && !urgent;
  }

  class LineBuffer {
    constructor(receive, onOverflow) {
      this.receive = receive;
      this.onOverflow = onOverflow;
      this.buffer = "";
      this.discard = false;
    }
    reset() {
      this.buffer = "";
      this.discard = false;
    }
    push(chunk) {
      for (const char of chunk) {
        if (char === "\n") {
          if (!this.discard) {
            const line = this.buffer.replace(/\r$/, "");
            if (line) this.receive(line);
          }
          this.buffer = "";
          this.discard = false;
        } else if (!this.discard) {
          if (this.buffer.length === 1024) {
            this.buffer = "";
            this.discard = true;
            this.onOverflow();
          } else {
            this.buffer += char;
          }
        }
      }
    }
  }

  globalThis.ROVProtocol = {
    links, motorIds, sensorStatus, commandText, parseReply, matchesReply, LineBuffer, imuSampleBytes, imuBatchCapacity,
  };
})();
