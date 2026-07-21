'use strict';
/**
 * Zero-dependency test suite (built-in node:test).
 * Run:  node --test
 */
const test = require('node:test');
const assert = require('node:assert');
const { PIDController, Direction, Mode } = require('./PIDController');

/** Deterministic monotonic clock: advances by a fixed step per call. */
function fakeClock(step = 0.1) {
  let t = 0;
  return () => { t += step; return t; };
}

test('anti-windup: integral is clamped and recovers in one step', () => {
  const pid = new PIDController(0, 1, 0, { setpoint: 100, outMin: 0, outMax: 10 });
  pid.compute(0, 1); // baseline
  let out;
  for (let i = 0; i < 50; i++) out = pid.compute(0, 1);
  assert.strictEqual(out, 10);              // clamped, not ~5000
  assert.strictEqual(pid.getComponents().i, 10);
  assert.strictEqual(pid.compute(200, 1), 0); // recovers immediately
});

test('derivative kick: setpoint step produces no spike', () => {
  const pid = new PIDController(0, 0, 5, { setpoint: 0 });
  pid.compute(10, 1);
  pid.setSetpoint(100);
  pid.compute(10, 1);
  assert.strictEqual(pid.getComponents().d, 0);
});

test('derivative reacts to measurement change', () => {
  const pid = new PIDController(0, 0, 5, { setpoint: 0 });
  pid.compute(10, 1);
  pid.compute(20, 1);
  assert.strictEqual(pid.getComponents().d, -50);
});

test('auto and explicit dt agree', () => {
  const auto = new PIDController(1, 0.5, 0.1, { setpoint: 50, clock: fakeClock(0.1) });
  const expl = new PIDController(1, 0.5, 0.1, { setpoint: 50 });
  for (const x of [0, 5, 12, 25, 40, 48, 55, 51]) {
    assert.ok(Math.abs(auto.compute(x) - expl.compute(x, 0.1)) < 1e-12);
  }
});

test('non-positive dt is skipped', () => {
  const pid = new PIDController(1, 1, 0, { setpoint: 10, outMin: -100, outMax: 100 });
  pid.compute(0, 1);
  const settled = pid.compute(0, 1);
  const before = pid.getComponents();
  assert.strictEqual(pid.compute(0, 0), settled);
  assert.strictEqual(pid.compute(0, -0.5), settled);
  assert.deepStrictEqual(pid.getComponents(), before);
});

test('reverse direction mirrors direct', () => {
  const direct = new PIDController(2, 0, 0, { setpoint: 0, outMin: -100, outMax: 100 });
  const reverse = new PIDController(2, 0, 0, { setpoint: 0, outMin: -100, outMax: 100, direction: Direction.REVERSE });
  assert.strictEqual(direct.compute(5, 1), -10);
  assert.strictEqual(reverse.compute(5, 1), 10);
});

test('derivative filter reduces derivative magnitude', () => {
  const unf = new PIDController(0, 0, 5, { derivativeFilter: 0 });
  const fil = new PIDController(0, 0, 5, { derivativeFilter: 1 });
  for (const pid of [unf, fil]) { pid.compute(0, 1); pid.compute(10, 1); }
  assert.strictEqual(unf.getComponents().d, -50);
  assert.strictEqual(fil.getComponents().d, -25);
});

test('bumpless transfer: re-engaging AUTOMATIC holds output', () => {
  const pid = new PIDController(1, 0, 0, { setpoint: 10, outMin: 0, outMax: 100, mode: Mode.MANUAL });
  pid.setOutput(40);
  assert.strictEqual(pid.compute(10, 1), 40);
  pid.setMode(Mode.AUTOMATIC);
  assert.strictEqual(pid.compute(10, 1), 40);
});

test('closed loop drives first-order plant to setpoint', () => {
  const pid = new PIDController(1, 0.5, 0, { setpoint: 50, outMin: 0, outMax: 100 });
  let m = 0; const dt = 0.1, tau = 5, gain = 2;
  for (let i = 0; i < 3000; i++) {
    const u = pid.compute(m, dt);
    m += dt * (gain * u - m) / tau;
  }
  assert.ok(Math.abs(m - 50) < 1);
});

test('cross-language numeric parity vector (matches Python & Java)', () => {
  const pid = new PIDController(1.0, 0.5, 0.1, {
    setpoint: 50.0, outMin: 0.0, outMax: 100.0, derivativeFilter: 0.5,
  });
  const inputs = [0.0, 5.0, 12.0, 22.0, 33.0, 41.0, 47.0, 50.0, 52.0, 51.0];
  const expected = [
    50.0,
    46.416666666666664,
    40.288888888888884,
    30.332407407407402,
    18.885339506172837,
    10.754449588477367,
    4.753707990397804,
    2.128089991998171,
    0.5067416599984762,
    2.3556180499987303,
  ];
  inputs.forEach((x, i) => {
    assert.strictEqual(pid.compute(x, 0.1), expected[i]);
  });
});
