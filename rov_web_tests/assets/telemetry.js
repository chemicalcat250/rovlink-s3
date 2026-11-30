(() => {
  "use strict";

  const marker = 0xA5;
  const wireLimit = 230;
  const maxRecords = 24;
  const rawLimit = wireLimit - 4;
  const ageUnitMs = 10;

  function crc16(bytes) {
    let crc = 0xFFFF;
    for (const value of bytes) {
      crc ^= value << 8;
      for (let bit = 0; bit < 8; bit++) {
        crc = ((crc << 1) ^ (crc & 0x8000 ? 0x1021 : 0)) & 0xFFFF;
      }
    }
    return crc;
  }

  function decodeCobs(encoded) {
    if (!encoded.length || encoded.length > rawLimit + 1) throw new Error("二进制帧长度无效");
    const out = new Uint8Array(encoded.length);
    let written = 0;
    for (let i = 0; i < encoded.length;) {
      const code = encoded[i++];
      const end = i + code - 1;
      if (!code || end > encoded.length) throw new Error("COBS 帧格式无效");
      out.set(encoded.subarray(i, end), written);
      written += end - i;
      i = end;
      if (code < 0xFF && i < encoded.length) out[written++] = 0;
    }
    return out.subarray(0, written);
  }

  function frameBytes(raw) {
    const wire = new Uint8Array(raw.length + 4);
    wire[1] = marker;
    let index = 3;
    let codeIndex = 2;
    let code = 1;
    for (const value of raw) {
      if (value === 0) {
        wire[codeIndex] = code;
        codeIndex = index++;
        code = 1;
      } else {
        wire[index++] = value;
        code++;
      }
    }
    wire[codeIndex] = code;
    return wire;
  }

  function packetHex(encoded) {
    return ["00", "A5", ...Array.from(encoded, (byte) => byte.toString(16).padStart(2, "0").toUpperCase()), "00"].join(" ");
  }

  function currentAge(reading, atMs) {
    if (reading.ageMs === null || reading.ageAtMs === atMs) return reading;
    return { ...reading, ageMs: reading.ageMs + ((atMs - reading.ageAtMs) >>> 0), ageAtMs: atMs };
  }

  function decode(encoded) {
    const raw = decodeCobs(encoded);
    if (raw.length < 12 || raw.length > rawLimit) throw new Error("遥测长度无效");
    const end = raw.length - 2;
    const data = new DataView(raw.buffer, raw.byteOffset, raw.length);
    if (crc16(raw.subarray(0, end)) !== data.getUint16(end, true)) throw new Error("遥测 CRC16 不匹配");
    const version = raw[0];
    const count = raw[1];
    const firstSequence = data.getUint32(2, true);
    let atMs = data.getUint32(6, true);
    if (version !== 1 || count > maxRecords || (count === 0) !== (firstSequence === 0)
        || (count && firstSequence + count - 1 > 0xFFFFFFFF)) throw new Error("遥测包头无效");
    const frames = [];
    let offset = 10;
    const number = (bytes, signed = false) => {
      if (offset + bytes > end) throw new Error("遥测记录截断");
      const value = bytes === 1 ? data.getUint8(offset)
        : signed ? data.getInt16(offset, true) : data.getUint16(offset, true);
      offset += bytes;
      return value;
    };
    const sensing = (flags) => {
      const status = flags & 7;
      if (status > 5) throw new Error("传感器状态无效");
      const age = flags & 8 ? number(1) : null;
      return { status, ageAtMs: atMs, ageMs: age === null ? null : age * ageUnitMs, ageLowerBound: age === 255 };
    };
    let attitude, depth, range;
    for (let i = 0; i < count; i++) {
      const delta = number(1);
      const mask = number(1);
      if (mask > 7 || (i === 0 && (delta !== 0 || mask !== 7))) throw new Error("遥测记录头无效");
      atMs = (atMs + delta) >>> 0;
      if (mask & 1) {
        const flags = number(1);
        if (flags & 0xF0) throw new Error("姿态标志位无效");
        const info = sensing(flags);
        attitude = { ...info, angles: info.ageMs === null ? null : [0, 1, 2].map(() => number(2, true) / 1000) };
      }
      if (mask & 2) {
        const flags = number(1);
        if (flags & 0x80) throw new Error("压力标志位无效");
        const surfaceKpa = number(2) / 100;
        const info = sensing(flags);
        const pressureKpa = info.ageMs === null ? null : number(2) / 100;
        const temperatureC = info.ageMs === null ? null : number(2, true) / 100;
        depth = {
          ...info, surfaceKpa, pressureKpa, temperatureC, zeroed: Boolean(flags & 0x10), zeroState: (flags >> 5) & 3,
          depthM: pressureKpa === null ? null : (pressureKpa - surfaceKpa) / 9.80665,
        };
      }
      if (mask & 4) {
        const flags = number(1);
        if (flags & 0xF0) throw new Error("测距标志位无效");
        const info = sensing(flags);
        range = { ...info, distanceMm: info.ageMs === null ? null : number(2) };
      }
      frames.push({
        sequence: firstSequence + i, atMs,
        attitude: currentAge(attitude, atMs), depth: currentAge(depth, atMs), range: currentAge(range, atMs),
      });
    }
    if (offset !== end) throw new Error("遥测包有多余字节");
    return { kind: "telemetry", raw: "SENS,ALL", frames, wireBytes: encoded.length + 3 };
  }

  // Builds the same bytes from simulated samples so the demo uses the real decoder.
  function encodeDemo(frames) {
    const first = frames[0];
    const u16 = (value) => [value & 0xFF, (value >>> 8) & 0xFF];
    const u32 = (value) => [...u16(value), ...u16(value >>> 16)];
    const raw = [1, 0, ...u32(first?.sequence ?? 0), ...u32(first?.atMs ?? 0)];
    const updated = (a, b) => a.status !== b.status || a.sampleMs !== b.sampleMs;
    const flags = (reading) => reading.status | (reading.sampleMs === null ? 0 : 8);
    const age = (frame, reading) => Math.min(255, Math.floor((frame.atMs - reading.sampleMs) / ageUnitMs));
    let previous = null;
    for (const frame of frames) {
      const { attitude, depth, range } = frame;
      const hasAttitude = !previous || updated(attitude, previous.attitude);
      const hasDepth = !previous || updated(depth, previous.depth) || depth.surfaceKpa !== previous.depth.surfaceKpa
        || depth.zeroed !== previous.depth.zeroed || depth.zeroState !== previous.depth.zeroState;
      const hasRange = !previous || updated(range, previous.range);
      const record = [previous ? frame.atMs - previous.atMs : 0, Number(hasAttitude) | (Number(hasDepth) << 1) | (Number(hasRange) << 2)];
      if (hasAttitude) {
        record.push(flags(attitude));
        if (attitude.sampleMs !== null) record.push(age(frame, attitude), ...attitude.angles.flatMap((angle) => u16(Math.round(angle * 1000))));
      }
      if (hasDepth) {
        record.push(flags(depth) | (depth.zeroed ? 0x10 : 0) | (depth.zeroState << 5), ...u16(Math.round(depth.surfaceKpa * 100)));
        if (depth.sampleMs !== null) record.push(age(frame, depth), ...u16(Math.round(depth.pressureKpa * 100)), ...u16(Math.round(depth.temperatureC * 100)));
      }
      if (hasRange) {
        record.push(flags(range));
        if (range.sampleMs !== null) record.push(age(frame, range), ...u16(range.distanceMm));
      }
      if (raw.length + record.length + 2 > rawLimit) break;
      raw.push(...record);
      raw[1]++;
      previous = frame;
    }
    raw.push(...u16(crc16(raw)));
    return frameBytes(raw);
  }

  globalThis.ROVTelemetry = { marker, wireLimit, maxRecords, decode, encodeDemo, packetHex };
})();
