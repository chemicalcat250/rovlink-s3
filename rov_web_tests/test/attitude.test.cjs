const assert = require("node:assert/strict");
const test = require("node:test");

globalThis.THREE = require("../assets/vendor/three.min.js");
require("../assets/attitude.js");

const radians = (values) => values.map((value) => value * Math.PI / 180);
function checkAngles(reference, input, expected) {
  const actual = reference.angles(radians(input));
  radians(expected).forEach((value, i) => assert.ok(Math.abs(actual[i] - value) < 1e-6));
}

test("removes sensor mounting tilt and resets heading independently", () => {
  const reference = ROVAttitude.createReference();
  reference.capture(radians([23, -17, 70]));
  checkAngles(reference, [23, -17, 70], [0, 0, 0]);
  checkAngles(reference, [23, -2, 70], [0, 15, 0]);
  checkAngles(reference, [36.57247, -16.55157, 66.06571], [13, 0, 0]);
  checkAngles(reference, [23, -17, 95], [0, 0, 25]);
});

test("re-zero uses the raw reading across the heading wrap", () => {
  const reference = ROVAttitude.createReference();
  reference.capture(radians([12, 32, 76]));
  const raw = Object.freeze(radians([23, -17, 175]));
  reference.capture(raw);
  checkAngles(reference, [23, -17, 175], [0, 0, 0]);
  checkAngles(reference, [23, -17, -165], [0, 0, 20]);
  assert.equal(ROVAttitude.createReference().angles(raw), raw);
});

test("zero requires a recent valid sample at the instant of the click", () => {
  const attitude = { status: 0, ageMs: 400, angles: [0, 0, 0] };
  const frame = { time: 1000, attitude };
  assert.ok(ROVAttitude.canZero(frame, 2600));
  assert.ok(!ROVAttitude.canZero(frame, 2601));
  assert.ok(!ROVAttitude.canZero(null, 1000));
  for (const invalid of [{ status: 2 }, { ageMs: null }, { angles: [0, NaN, 0] }]) {
    assert.ok(!ROVAttitude.canZero({ ...frame, attitude: { ...attitude, ...invalid } }, 1000));
  }
});
