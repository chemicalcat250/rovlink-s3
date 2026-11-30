(() => {
  "use strict";

  const views = {
    oblique: { label: "斜视", eye: [0.72, 0.48, 1] },
    side: { label: "侧视", eye: [0, 0.02, 1] },
    top: { label: "俯视", eye: [0, 1, 0] },
  };
  const metrics = [
    ["pitch", "俯仰", "°"], ["roll", "横滚", "°"], ["yaw", "偏航", "°"],
    ["depth", "相对水深", "m"], ["range", "超声测距", "m"],
  ];
  const degrees = 180 / Math.PI;

  function text(element, value) {
    if (element.textContent !== value) element.textContent = value;
  }

  function buildVehicle(T) {
    const robot = new T.Group();
    const alloy = new T.MeshStandardMaterial({ color: 0xabbdc3, metalness: 0.58, roughness: 0.32 });
    const graphite = new T.MeshStandardMaterial({ color: 0x182f3b, metalness: 0.35, roughness: 0.4 });
    const foam = new T.MeshStandardMaterial({ color: 0xffa51d, roughness: 0.49 });
    const ivory = new T.MeshStandardMaterial({ color: 0xd7e7e0, roughness: 0.31, metalness: 0.21 });
    const lens = new T.MeshStandardMaterial({ color: 0x16394d, roughness: 0.12, metalness: 0.72 });
    const lamp = new T.MeshBasicMaterial({ color: 0xe9ffed });
    const sphere = new T.SphereGeometry(1, 28, 18);
    const box = new T.BoxGeometry(1, 1, 1);
    const cylinder = new T.CylinderGeometry(1, 1, 1, 28);
    const up = new T.Vector3(0, 1, 0);
    function part(geometry, material, x, y, z, sx, sy, sz, parent = robot) {
      const mesh = new T.Mesh(geometry, material);
      mesh.position.set(x, y, z);
      mesh.scale.set(sx, sy, sz);
      parent.add(mesh);
      return mesh;
    }
    function rod(start, end, radius, material, parent = robot) {
      const a = new T.Vector3(...start);
      const direction = new T.Vector3(...end).sub(a);
      const center = a.addScaledVector(direction, 0.5);
      const bar = part(cylinder, material, center.x, center.y, center.z, radius, direction.length(), radius, parent);
      bar.quaternion.setFromUnitVectors(up, direction.normalize());
      return bar;
    }
    function hoop(radius, thickness, material, offset, parent) {
      const ring = new T.Mesh(new T.TorusGeometry(radius, thickness, 8, 40), material);
      ring.position.z = offset;
      parent.add(ring);
    }
    function thruster(x, y, z, vertical) {
      const group = new T.Group();
      group.position.set(x, y, z);
      if (vertical) group.rotation.x = -Math.PI / 2;
      else group.rotation.y = Math.PI / 2;
      robot.add(group);
      const shell = new T.Mesh(
        new T.CylinderGeometry(0.35, 0.35, 0.43, 40, 1, true),
        new T.MeshStandardMaterial({ color: 0x254351, side: T.DoubleSide, metalness: 0.35, roughness: 0.44 }),
      );
      shell.rotation.x = Math.PI / 2;
      group.add(shell);
      hoop(0.35, 0.034, alloy, 0.215, group);
      hoop(0.35, 0.034, graphite, -0.215, group);
      part(sphere, alloy, 0, 0, 0.055, 0.09, 0.09, 0.13, group);
      for (let i = 0; i < 5; i++) {
        const angle = i * Math.PI * 2 / 5;
        const blade = part(sphere, graphite, 0.19 * Math.cos(angle), 0.19 * Math.sin(angle), 0, 0.15, 0.054, 0.034, group);
        blade.rotation.set(0.45, 0, angle + 0.22, "ZYX");
      }
    }

    // X is bow, Z is starboard, Y is up in the model's Three.js frame.
    rod([-0.95, 0.12, 0], [0.94, 0.12, 0], 0.36, ivory);
    for (const x of [-0.81, 0.62, 0.92]) rod([x - 0.045, 0.12, 0], [x + 0.045, 0.12, 0], 0.379, graphite);
    part(sphere, lens, 0.99, 0.12, 0, 0.35, 0.332, 0.332);
    rod([1.29, 0.12, 0], [1.34, 0.12, 0], 0.15, graphite);
    rod([1.34, 0.12, 0], [1.35, 0.12, 0], 0.125, alloy);
    part(sphere, lens, 1.35, 0.12, 0, 0.034, 0.109, 0.109);
    part(sphere, graphite, -0.95, 0.12, 0, 0.17, 0.345, 0.345);
    for (const side of [-1, 1]) {
      const z = side * 0.56;
      rod([-0.99, 0.51, z], [0.99, 0.51, z], 0.145, foam);
      for (const x of [-0.99, 0.99]) part(sphere, foam, x, 0.51, z, 0.18, 0.145, 0.145);
      for (const x of [-0.68, 0.67]) {
        rod([x - 0.033, 0.51, z], [x + 0.033, 0.51, z], 0.153, graphite);
        rod([x, 0.47, z], [x + 0.11, -0.44, side * 0.66], 0.049, alloy);
      }
      rod([-1.18, -0.47, side * 0.66], [1.1, -0.47, side * 0.66], 0.068, graphite);
      rod([1.1, -0.47, side * 0.66], [1.36, -0.33, side * 0.66], 0.068, graphite);
      part(box, alloy, -0.35, 0.02, side * 0.61, 0.26, 0.13, 0.52);
      thruster(-0.35, 0.035, side * 0.95, false);
      rod([0.85, 0.24, side * 0.52], [1.08, 0.24, side * 0.52], 0.116, graphite);
      rod([1.08, 0.24, side * 0.52], [1.085, 0.24, side * 0.52], 0.09, lamp);
    }
    for (const x of [-0.74, 0.69]) {
      rod([x, -0.41, -0.65], [x, -0.41, 0.65], 0.053, alloy);
      rod([x, 0.41, -0.58], [x, 0.41, 0.58], 0.045, alloy);
    }
    thruster(-0.62, 0.57, 0, true);
    return robot;
  }

  function addWater(T, scene) {
    scene.fog = new T.FogExp2(0x124e5e, 0.066);
    scene.add(new T.HemisphereLight(0xd5ffff, 0x7eafa4, 2.3));
    const sunlight = new T.DirectionalLight(0xfff1ce, 2.7);
    sunlight.position.set(1, 5, 3);
    scene.add(sunlight);
    const rim = new T.DirectionalLight(0x9be3ff, 2.1);
    rim.position.set(-3, 4, -2);
    scene.add(rim);
    const floor = new T.PlaneGeometry(65, 65, 100, 100);
    floor.rotateX(-Math.PI / 2);
    const vertices = floor.getAttribute("position");
    const colors = [];
    const sand = new T.Color(0x598d87);
    for (let i = 0; i < vertices.count; i++) {
      const x = vertices.getX(i), z = vertices.getZ(i);
      const wave = Math.sin(x * 0.61 + Math.sin(z * 0.53)) * Math.cos(z * 0.38);
      const height = -2.13 + 0.14 * wave + 0.09 * Math.sin(z + x * 0.47);
      vertices.setY(i, height);
      const ambientShadow = 1 - 0.40 * Math.exp(-0.58 * x * x - z * z);
      const shade = ambientShadow * (0.58 + 0.19 * wave + 0.08 * Math.sin(3.4 * x + Math.sin(z * 1.25)));
      colors.push(sand.r * shade, sand.g * shade, sand.b * shade);
    }
    floor.setAttribute("color", new T.Float32BufferAttribute(colors, 3));
    floor.computeVertexNormals();
    scene.add(new T.Mesh(floor, new T.MeshStandardMaterial({ vertexColors: true, roughness: 0.95 })));

    // Sparse suspended particles and a level reference ring are fixed in world space.
    const points = [];
    let seed = 73;
    const random = () => ((seed = (1664525 * seed + 1013904223) >>> 0) / 4294967296);
    const rockGeometry = new T.IcosahedronGeometry(1, 0);
    const rockMaterial = new T.MeshStandardMaterial({ color: 0x547e78, roughness: 1, flatShading: true });
    const grass = [];
    for (const [x, z] of [[-3.7, 0.4], [2.2, -4], [-1.8, -3.8], [-5.7, -5.3], [3.5, 0.3]]) {
      for (let i = 0; i < 3; i++) {
        const stone = new T.Mesh(rockGeometry, rockMaterial);
        stone.position.set(x + random() - 0.5, -2.06, z + random() - 0.5);
        stone.rotation.y = random() * 6;
        stone.scale.set(0.18 + 0.42 * random(), 0.11 + 0.17 * random(), 0.19 + 0.34 * random());
        scene.add(stone);
      }
      for (let i = 0; i < 16; i++) {
        const baseX = x + 0.8 * random() - 0.4, baseZ = z + 0.6 * random() - 0.3;
        const height = 0.45 + random() * 0.56, bend = random() * 0.43 - 0.18, width = 0.035 + random() * 0.043;
        const left = [baseX - width, -2.24, baseZ], right = [baseX + width, -2.24, baseZ];
        const middleLeft = [baseX + bend - width * 0.65, -2.24 + height * 0.6, baseZ + 0.035];
        const middleRight = [middleLeft[0] + 1.3 * width, middleLeft[1], middleLeft[2]];
        const tip = [baseX + 2.9 * bend + 0.10, -2.24 + height, baseZ + 0.10];
        grass.push(...left, ...right, ...middleLeft, ...right, ...middleRight, ...middleLeft, ...middleLeft, ...middleRight, ...tip);
      }
    }
    const blades = new T.BufferGeometry();
    blades.setAttribute("position", new T.Float32BufferAttribute(grass, 3));
    blades.computeVertexNormals();
    scene.add(new T.Mesh(blades, new T.MeshStandardMaterial({ color: 0x397965, side: T.DoubleSide, roughness: 1 })));
    for (let i = 0; i < 370; i++) points.push((random() - 0.5) * 24, random() * 8 - 1.6, (random() - 0.5) * 24);
    const particles = new T.BufferGeometry();
    particles.setAttribute("position", new T.Float32BufferAttribute(points, 3));
    scene.add(new T.Points(particles, new T.PointsMaterial({ color: 0xc4f4e3, size: 0.018, transparent: true, opacity: 0.48, depthWrite: false })));
    const marks = [];
    for (let i = 0; i < 72; i++) {
      const angle = i * Math.PI / 36;
      const end = i % 6 === 0 ? 1.80 : 1.70;
      for (const radius of [1.64, end]) marks.push(radius * Math.cos(angle), -0.99, radius * Math.sin(angle));
    }
    const marker = new T.BufferGeometry();
    marker.setAttribute("position", new T.Float32BufferAttribute(marks, 3));
    scene.add(new T.LineSegments(marker, new T.LineBasicMaterial({ color: 0xace3d8, transparent: true, opacity: 0.48 })));
  }

  function createScene(stage, bow, onLoss, onRestored) {
    const T = globalThis.THREE;
    const renderer = new T.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setClearColor(0x124e5e, 0);
    const canvas = renderer.domElement;
    canvas.setAttribute("aria-label", "水下机器人姿态模型");
    canvas.setAttribute("role", "img");
    canvas.addEventListener("webglcontextlost", onLoss);
    canvas.addEventListener("webglcontextrestored", onRestored);
    stage.prepend(canvas);
    const scene = new T.Scene();
    const camera = new T.PerspectiveCamera(33, 1, 0.1, 80);
    const robot = buildVehicle(T);
    scene.add(robot);
    addWater(T, scene);
    const bowTip = new T.Vector3();
    let width = 0, height = 0, currentView;
    function draw(angles, view) {
      const w = stage.clientWidth, h = stage.clientHeight;
      if (!w || !h) return;
      if (w !== width || h !== height || view !== currentView) {
        width = w;
        height = h;
        currentView = view;
        renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.75));
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        camera.position.fromArray(views[view].eye).normalize().multiplyScalar(5.6 * Math.max(1, 1.38 / camera.aspect));
        if (view === "top") camera.up.set(0, 0, -1);
        else camera.up.set(0, 1, 0);
        camera.lookAt(0, -0.10, 0);
      }
      const [roll, pitch, yaw] = angles || [0, 0, 0];
      // Intrinsic Z-Y-X rotations in the IMU frame map to -Y, +Z, +X here.
      robot.rotation.set(roll, -yaw, pitch, "YZX");
      renderer.render(scene, camera);
      bowTip.set(1.36, 0.25, 0);
      robot.localToWorld(bowTip).project(camera);
      bow.style.left = ((bowTip.x + 1) * 50) + "%";
      bow.style.top = ((1 - bowTip.y) * 50) + "%";
    }
    return { draw };
  }

  function create(host, { onZero } = {}) {
    host.innerHTML = `
      <div class="vehicle-layout">
        <section class="vehicle-panel" aria-label="水下姿态">
          <div class="vehicle-heading"><h2>水下姿态</h2>
            <div class="vehicle-views" role="group" aria-label="模型视角">${Object.entries(views).map(([key, view]) =>
              `<button type="button" data-vehicle-view="${key}" aria-pressed="${key === "oblique"}">${view.label}</button>`).join("")}</div>
          </div>
          <div class="vehicle-stage">
            <span class="vehicle-sync"></span><span class="vehicle-bow" hidden>车头</span>
            <p class="vehicle-fallback" hidden>当前设备无法绘制三维场景，可在姿态读数中查看角度。</p>
          </div>
          <p class="vehicle-caption">虚线圆环表示水平面，海底为示意背景。俯仰为正时车头抬高，横滚为正时右侧下沉。</p>
        </section>
        <section class="vehicle-panel vehicle-instruments" aria-label="姿态与距离读数">
          <div class="vehicle-heading"><h2>姿态与距离</h2><button type="button" class="button outline vehicle-poll" data-poll="all" aria-pressed="false">连续读取</button><a class="vehicle-connect" href="#links">前往总览连接</a></div>
          <div class="vehicle-reference">
            <div><button type="button" class="button outline" data-vehicle-zero aria-describedby="vehicle-zero-help" disabled>姿态归零</button>
              <span data-vehicle-reference role="status">使用 IMU 原始姿态</span></div>
            <p id="vehicle-zero-help">放平车身，让车头朝向正前方，再点击归零。</p>
          </div>
          <dl class="vehicle-metrics">${metrics.map(([key, label, unit]) =>
            `<div data-vehicle-metric="${key}"><dt>${label}</dt><dd><b>—</b><span>${unit}</span></dd><dd class="vehicle-note"></dd></div>`).join("")}</dl>
        </section>
      </div>`;
    const stage = host.querySelector(".vehicle-stage");
    const badge = host.querySelector(".vehicle-sync");
    const bow = host.querySelector(".vehicle-bow");
    const fallback = host.querySelector(".vehicle-fallback");
    const zero = host.querySelector("[data-vehicle-zero]");
    const referenceLabel = host.querySelector("[data-vehicle-reference]");
    const buttons = Array.from(host.querySelectorAll("[data-vehicle-view]"));
    const fields = metrics.map(([key]) => {
      const field = host.querySelector(`[data-vehicle-metric="${key}"]`);
      return { number: field.querySelector("b"), note: field.querySelector(".vehicle-note"), field };
    });
    let scene, unavailable = false, visible = false, frame = null, view = "oblique", request = 0, timer;
    let orientation = null;

    function markUnavailable(failed) {
      unavailable = failed;
      bow.hidden = failed;
      fallback.hidden = !failed;
      for (const button of buttons) button.disabled = failed;
    }
    function readingNote(reading, valid) {
      if (!valid) return reading && reading.status !== 0 ? (ROVProtocol.sensorStatus[reading.status] || "采集异常") : "等待有效样本";
      if (reading.status !== 0) return (ROVProtocol.sensorStatus[reading.status] || "采集异常") + "，显示上次读数";
      const age = (reading.ageMs ?? 0) + Math.max(0, Date.now() - frame.time);
      if (age > 2000) return "已有 " + Math.floor(age / 1000) + " 秒未更新";
      return "";
    }
    function refreshReadings() {
      const raw = frame?.attitude?.angles;
      const angles = raw && orientation ? orientation.angles(raw) : raw;
      const attitudeOK = angles?.length === 3 && angles.every(Number.isFinite);
      const attitudeNote = readingNote(frame?.attitude, attitudeOK);
      zero.disabled = !onZero || !ROVAttitude.canZero(frame);
      text(zero, orientation?.calibrated ? "重新归零" : "姿态归零");
      text(referenceLabel, orientation?.calibrated ? "已使用归零参考" : "使用 IMU 原始姿态");
      const toDegrees = i => attitudeOK ? angles[i] * degrees : null;
      const rangeM = Number.isFinite(frame?.range?.distanceMm) ? frame.range.distanceMm / 1000 : null;
      const depthM = frame?.depth?.depthM;
      const values = [toDegrees(1), toDegrees(0), toDegrees(2), depthM, rangeM];
      const direction = (v, negative, positive, level) => Math.abs(v) < 0.5 ? level : v > 0 ? positive : negative;
      const notes = [
        direction(values[0], "车头朝下", "车头抬高", "车头接近水平"),
        direction(values[1], "左侧下沉", "右侧下沉", "左右接近水平"),
        direction(values[2], "朝参考方向左偏", "朝参考方向右偏", "接近参考方向"),
        frame?.depth?.zeroed ? "相对归零时的水面" : "按标准气压估算",
        "探头到回波目标的距离",
      ];
      const alerts = [attitudeNote, attitudeNote, attitudeNote, readingNote(frame?.depth, Number.isFinite(depthM)), readingNote(frame?.range, Number.isFinite(rangeM))];
      fields.forEach(({ field, number, note }, i) => {
        const value = values[i];
        const digits = i < 3 ? 1 : 3;
        const rounded = Math.abs(value) < 0.5 / 10 ** digits ? 0 : value;
        text(number, Number.isFinite(value) ? rounded.toFixed(digits) : "—");
        text(note, alerts[i] || notes[i]);
        field.classList.toggle("vehicle-old", Boolean(alerts[i]) && Boolean(frame));
      });
      text(badge, !frame ? "等待遥测 · 模型示意" : !attitudeOK ? "暂无姿态 · 模型示意" : attitudeNote ? "上次有效姿态" : "实时姿态");
      badge.dataset.fresh = String(Boolean(attitudeOK && !attitudeNote));
      return attitudeOK ? angles : null;
    }
    function paint() {
      request = 0;
      if (!visible || document.hidden) return;
      const angles = refreshReadings();
      if (!unavailable) {
        if (!scene) {
          try {
            scene = createScene(stage, bow, () => markUnavailable(true), () => { markUnavailable(false); schedule(); });
            bow.hidden = false;
          } catch {
            markUnavailable(true);
            return;
          }
        }
        scene.draw(angles, view);
      }
    }
    function schedule() {
      if (visible && !document.hidden && !request) request = requestAnimationFrame(paint);
    }
    new ResizeObserver(schedule).observe(stage);
    document.addEventListener("visibilitychange", schedule);
    zero.addEventListener("click", () => {
      if (onZero && ROVAttitude.canZero(frame)) onZero();
      schedule();
    });
    for (const button of buttons) {
      button.addEventListener("click", () => {
        view = button.dataset.vehicleView;
        for (const option of buttons) option.setAttribute("aria-pressed", String(option === button));
        schedule();
      });
    }
    return {
      update(latest, reference) {
        frame = latest;
        orientation = reference;
        schedule();
      },
      setVisible(show) {
        if (visible === show) return;
        visible = show;
        if (show) {
          schedule();
          timer = setInterval(() => { if (!document.hidden) refreshReadings(); }, 1000);
        } else {
          clearInterval(timer);
          cancelAnimationFrame(request);
          request = 0;
        }
      },
    };
  }
  globalThis.ROVVehicle = { create };
})();
