'use strict';
/**
 * Production-grade PID controller (Node.js port).
 *
 * Symmetric in behaviour with the Python and Java implementations that ship
 * alongside this file. It protects against **integral windup** (the integral
 * term is pre-scaled and clamped to the output limits) and **derivative kick**
 * (the derivative acts on the measurement, not on the error). Time (`dt`) is
 * handled dynamically from `process.hrtime.bigint()`, or supplied explicitly
 * for fixed-step loops and deterministic tests.
 *
 * @module PIDController
 */

/** @enum {string} Sign of the control action. */
const Direction = Object.freeze({ DIRECT: 'DIRECT', REVERSE: 'REVERSE' });

/** @enum {string} Controller engagement mode. */
const Mode = Object.freeze({ AUTOMATIC: 'AUTOMATIC', MANUAL: 'MANUAL' });

/**
 * @param {number} value
 * @param {number} low
 * @param {number} high
 * @returns {number}
 */
function clamp(value, low, high) {
  if (value > high) return high;
  if (value < low) return low;
  return value;
}

/** Default high-resolution monotonic clock, in seconds. */
function defaultClock() {
  if (typeof process !== 'undefined' && process.hrtime && process.hrtime.bigint) {
    return Number(process.hrtime.bigint()) / 1e9;
  }
  return performance.now() / 1000; // browser / worker fallback
}

/**
 * @typedef {Object} PIDOptions
 * @property {number} [setpoint=0]           Target value for the process variable.
 * @property {number} [outMin=-Infinity]     Lower output limit (also bounds the integral).
 * @property {number} [outMax=Infinity]      Upper output limit (also bounds the integral).
 * @property {string} [direction=Direction.DIRECT]  DIRECT or REVERSE.
 * @property {number} [derivativeFilter=0]   Derivative low-pass time constant Tf (s); 0 disables.
 * @property {string} [mode=Mode.AUTOMATIC]  AUTOMATIC (compute) or MANUAL (hold).
 * @property {function():number} [clock]     Monotonic seconds source (injectable for tests).
 */

class PIDController {
  /**
   * @param {number} kp Proportional gain (>= 0).
   * @param {number} ki Integral gain (>= 0).
   * @param {number} kd Derivative gain (>= 0).
   * @param {PIDOptions} [options]
   */
  constructor(kp, ki, kd, options = {}) {
    const {
      setpoint = 0,
      outMin = -Infinity,
      outMax = Infinity,
      direction = Direction.DIRECT,
      derivativeFilter = 0,
      mode = Mode.AUTOMATIC,
      clock = defaultClock,
    } = options;

    if (outMin >= outMax) throw new RangeError('outMin must be strictly less than outMax');
    if (derivativeFilter < 0) throw new RangeError('derivativeFilter (Tf) must be >= 0');

    this._clock = clock;
    this._outMin = outMin;
    this._outMax = outMax;
    this._setpoint = setpoint;
    this._tf = derivativeFilter;
    this._mode = mode;
    this._direction = direction;
    this._sign = direction === Direction.REVERSE ? -1 : 1;

    this._kp = 0; this._ki = 0; this._kd = 0;
    this.setTunings(kp, ki, kd);

    this._integral = clamp(0, this._outMin, this._outMax);
    this._lastInput = 0;
    this._lastDeriv = 0;        // filtered derivative term (D)
    this._lastTime = null;
    this._lastOutput = clamp(0, this._outMin, this._outMax);
    this._initialized = false;  // do we have a valid measurement baseline?

    this._pTerm = 0;
    this._iTerm = this._integral;
    this._dTerm = 0;
  }

  /**
   * Advance the controller by one step and return the clamped output.
   * @param {number} input Current process variable (measurement).
   * @param {number} [dt] Elapsed seconds; measured from the clock when omitted.
   *   `dt <= 0` skips the update (returns the last output) to avoid a divide-by-zero.
   * @returns {number}
   */
  compute(input, dt) {
    if (this._mode === Mode.MANUAL) return this._lastOutput;

    // Resolve dt.
    let resolvedDt;
    if (dt === undefined || dt === null) {
      const now = this._clock();
      resolvedDt = this._lastTime === null ? null : now - this._lastTime;
      this._lastTime = now;
    } else {
      resolvedDt = dt;
    }

    // First sample / re-engage: seed baseline, emit clamped P-only action.
    if (!this._initialized || resolvedDt === null) {
      this._lastInput = input;
      this._initialized = true;
      const error = this._setpoint - input;
      this._pTerm = this._kp * error;
      this._iTerm = this._integral;
      this._dTerm = 0;
      const output = clamp(this._pTerm + this._integral, this._outMin, this._outMax);
      this._lastOutput = output;
      return output;
    }

    // Stability guard: stalled / non-monotonic clock.
    if (resolvedDt <= 0) return this._lastOutput;

    // Standard PID step.
    const error = this._setpoint - input;
    const dInput = input - this._lastInput;

    const p = this._kp * error;

    // Anti-windup: accumulate the scaled integral and clamp to output limits.
    this._integral = clamp(
      this._integral + this._ki * error * resolvedDt,
      this._outMin,
      this._outMax,
    );

    // Derivative on measurement + unified first-order low-pass (Tf == 0 -> plain).
    const d = (this._tf / (this._tf + resolvedDt)) * this._lastDeriv
      - (this._kd / (this._tf + resolvedDt)) * dInput;

    const output = clamp(p + this._integral + d, this._outMin, this._outMax);

    this._lastInput = input;
    this._lastDeriv = d;
    this._lastOutput = output;
    this._pTerm = p; this._iTerm = this._integral; this._dTerm = d;
    return output;
  }

  /**
   * Update gains. Gains must be non-negative; use {@link setDirection} for sign.
   * @param {number} kp @param {number} ki @param {number} kd
   */
  setTunings(kp, ki, kd) {
    if (kp < 0 || ki < 0 || kd < 0) {
      throw new RangeError('gains must be non-negative; use setDirection for sign');
    }
    this._userKp = kp; this._userKi = ki; this._userKd = kd;
    this._kp = this._sign * kp;
    this._ki = this._sign * ki;
    this._kd = this._sign * kd;
  }

  /**
   * Update output limits and re-clamp the integral and last output.
   * @param {number} outMin @param {number} outMax
   */
  setLimits(outMin, outMax) {
    if (outMin >= outMax) throw new RangeError('outMin must be strictly less than outMax');
    this._outMin = outMin;
    this._outMax = outMax;
    this._integral = clamp(this._integral, outMin, outMax);
    this._lastOutput = clamp(this._lastOutput, outMin, outMax);
  }

  /** @param {number} setpoint Change the target (safe mid-run; no derivative kick). */
  setSetpoint(setpoint) { this._setpoint = setpoint; }

  /** @param {string} direction Flip the sign of the control action. */
  setDirection(direction) {
    this._direction = direction;
    this._sign = direction === Direction.REVERSE ? -1 : 1;
    this.setTunings(this._userKp, this._userKi, this._userKd);
  }

  /** @param {number} tf Derivative low-pass time constant Tf (seconds, >= 0). */
  setDerivativeFilter(tf) {
    if (tf < 0) throw new RangeError('derivativeFilter (Tf) must be >= 0');
    this._tf = tf;
  }

  /** @param {string} mode Switch AUTOMATIC/MANUAL; re-engaging AUTOMATIC is bumpless. */
  setMode(mode) {
    if (mode === Mode.AUTOMATIC && this._mode === Mode.MANUAL) {
      this._integral = clamp(this._lastOutput, this._outMin, this._outMax);
      this._lastDeriv = 0;
      this._initialized = false;
    }
    this._mode = mode;
  }

  /** @param {number} value Manually drive the output (MANUAL mode / bumpless seed). */
  setOutput(value) { this._lastOutput = clamp(value, this._outMin, this._outMax); }

  /** Clear all accumulated state (integral, derivative, timing). */
  reset() {
    this._integral = clamp(0, this._outMin, this._outMax);
    this._lastInput = 0;
    this._lastDeriv = 0;
    this._lastTime = null;
    this._lastOutput = clamp(0, this._outMin, this._outMax);
    this._initialized = false;
    this._pTerm = 0;
    this._iTerm = this._integral;
    this._dTerm = 0;
  }

  /**
   * Last (P, I, D) contributions for telemetry/tuning.
   * @returns {{p: number, i: number, d: number}}
   */
  getComponents() { return { p: this._pTerm, i: this._iTerm, d: this._dTerm }; }

  get output() { return this._lastOutput; }
  get integral() { return this._integral; }
  get setpoint() { return this._setpoint; }
  get mode() { return this._mode; }
  get tunings() { return { kp: this._userKp, ki: this._userKi, kd: this._userKd }; }
  get limits() { return { min: this._outMin, max: this._outMax }; }
}

module.exports = { PIDController, Direction, Mode };
