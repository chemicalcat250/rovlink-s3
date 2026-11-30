(() => {
  "use strict";

  function canZero(frame, now = Date.now()) {
    const attitude = frame?.attitude;
    return Boolean(globalThis.THREE && attitude?.status === 0 &&
      attitude.angles?.length === 3 && attitude.angles.every(Number.isFinite) &&
      Number.isFinite(frame.time) && Number.isFinite(attitude.ageMs) && attitude.ageMs >= 0 &&
      !attitude.ageLowerBound && attitude.ageMs + Math.max(0, now - frame.time) <= 2000);
  }

  function createReference() {
    let basis = null;
    function capture([roll, pitch, yaw]) {
      const euler = new THREE.Euler(roll, pitch, yaw, "ZYX");
      const sensorAtZero = new THREE.Quaternion().setFromEuler(euler);
      const heading = new THREE.Quaternion().setFromEuler(euler.set(0, 0, yaw));
      // At zero, the level vehicle faces the horizontal heading of the sensor.
      // bodyToSensor removes the fixed mounting tilt; worldToReference makes that heading zero.
      basis = {
        bodyToSensor: sensorAtZero.invert().multiply(heading),
        worldToReference: heading.invert(),
        rotation: new THREE.Quaternion(), euler,
      };
    }

    function angles(raw) {
      if (!basis || !raw) return raw;
      const { euler, rotation, worldToReference, bodyToSensor } = basis;
      rotation.setFromEuler(euler.set(raw[0], raw[1], raw[2], "ZYX"));
      rotation.premultiply(worldToReference).multiply(bodyToSensor);
      euler.setFromQuaternion(rotation, "ZYX");
      return [euler.x, euler.y, euler.z].map((angle) => Math.abs(angle) < 1e-12 ? 0 : angle);
    }

    return { capture, angles, get calibrated() { return basis !== null; } };
  }

  globalThis.ROVAttitude = { createReference, canZero };
})();
