// Production-grade PID controller (Java port, baseline Java 8).
//
// Symmetric in behaviour with the Python and Java implementations that ship
// alongside this file: anti-windup via a clamped, pre-scaled integral, and
// derivative-kick suppression via derivative-on-measurement with an optional
// first-order low-pass filter. Time (dt) is handled dynamically from an
// injectable high-resolution clock (default System.nanoTime), or supplied
// explicitly for fixed-step loops and deterministic tests.
//
// Default package keeps this a drop-in runnable reference
// (`javac *.java && java Example`); add `package com.controls.pid;` when
// integrating into a real code base.

import java.util.function.DoubleSupplier;

public final class PIDController {

    /** Sign of the control action. */
    public enum Direction {
        DIRECT(1), REVERSE(-1);
        final int sign;
        Direction(int sign) { this.sign = sign; }
    }

    /** Controller engagement mode. */
    public enum Mode { AUTOMATIC, MANUAL }

    private final DoubleSupplier clock;

    private double outMin;
    private double outMax;
    private double setpoint;
    private double tf;                // derivative low-pass time constant
    private Mode mode;
    private Direction direction;
    private int sign;

    private double userKp, userKi, userKd;
    private double kp, ki, kd;        // effective (direction-signed) gains

    private double integral;
    private double lastInput;
    private double lastDeriv;         // filtered derivative term (D)
    private Double lastTime;          // null until the first clock read
    private double lastOutput;
    private boolean initialized;      // do we have a valid measurement baseline?

    private double pTerm, iTerm, dTerm;   // telemetry

    // ------------------------------------------------------------- construction
    private PIDController(Builder b) {
        if (b.outMin >= b.outMax) {
            throw new IllegalArgumentException("outMin must be strictly less than outMax");
        }
        if (b.derivativeFilter < 0.0) {
            throw new IllegalArgumentException("derivativeFilter (Tf) must be >= 0");
        }
        this.clock = b.clock;
        this.outMin = b.outMin;
        this.outMax = b.outMax;
        this.setpoint = b.setpoint;
        this.tf = b.derivativeFilter;
        this.mode = b.mode;
        this.direction = b.direction;
        this.sign = b.direction.sign;
        setTunings(b.kp, b.ki, b.kd);

        this.integral = clamp(0.0, outMin, outMax);
        this.lastInput = 0.0;
        this.lastDeriv = 0.0;
        this.lastTime = null;
        this.lastOutput = clamp(0.0, outMin, outMax);
        this.initialized = false;
        this.pTerm = 0.0;
        this.iTerm = integral;
        this.dTerm = 0.0;
    }

    /** Minimal controller: gains only, no limits, DIRECT, AUTOMATIC. */
    public PIDController(double kp, double ki, double kd) {
        this(new Builder(kp, ki, kd));
    }

    /** Common controller: gains, setpoint and output limits. */
    public PIDController(double kp, double ki, double kd,
                         double setpoint, double outMin, double outMax) {
        this(new Builder(kp, ki, kd).setpoint(setpoint).limits(outMin, outMax));
    }

    /** Fluent builder — the idiomatic analog of the Python kwargs / Node options object. */
    public static final class Builder {
        private final double kp, ki, kd;
        private double setpoint = 0.0;
        private double outMin = Double.NEGATIVE_INFINITY;
        private double outMax = Double.POSITIVE_INFINITY;
        private Direction direction = Direction.DIRECT;
        private double derivativeFilter = 0.0;
        private Mode mode = Mode.AUTOMATIC;
        private DoubleSupplier clock = () -> System.nanoTime() / 1e9;

        public Builder(double kp, double ki, double kd) {
            this.kp = kp; this.ki = ki; this.kd = kd;
        }
        public Builder setpoint(double v) { this.setpoint = v; return this; }
        public Builder limits(double min, double max) { this.outMin = min; this.outMax = max; return this; }
        public Builder direction(Direction d) { this.direction = d; return this; }
        public Builder derivativeFilter(double tf) { this.derivativeFilter = tf; return this; }
        public Builder mode(Mode m) { this.mode = m; return this; }
        public Builder clock(DoubleSupplier c) { this.clock = c; return this; }
        public PIDController build() { return new PIDController(this); }
    }

    private static double clamp(double value, double low, double high) {
        if (value > high) return high;
        if (value < low) return low;
        return value;
    }

    // ----------------------------------------------------------------- compute
    /** Advance one step using dt measured from the injected clock. */
    public double compute(double input) {
        return computeInternal(input, 0.0, true);
    }

    /** Advance one step using an explicit dt (seconds). dt {@literal <=} 0 is skipped. */
    public double compute(double input, double dt) {
        return computeInternal(input, dt, false);
    }

    private double computeInternal(double input, double dt, boolean auto) {
        if (mode == Mode.MANUAL) {
            return lastOutput;
        }

        // Resolve dt.
        double resolvedDt;
        boolean haveDt;
        if (auto) {
            double now = clock.getAsDouble();
            if (lastTime == null) {
                haveDt = false;
                resolvedDt = 0.0;
            } else {
                haveDt = true;
                resolvedDt = now - lastTime;
            }
            lastTime = now;
        } else {
            haveDt = true;
            resolvedDt = dt;
        }

        // First sample / re-engage: seed baseline, emit clamped P-only action.
        if (!initialized || !haveDt) {
            lastInput = input;
            initialized = true;
            double error = setpoint - input;
            pTerm = kp * error;
            iTerm = integral;
            dTerm = 0.0;
            lastOutput = clamp(pTerm + integral, outMin, outMax);
            return lastOutput;
        }

        // Stability guard: stalled / non-monotonic clock.
        if (resolvedDt <= 0.0) {
            return lastOutput;
        }

        // Standard PID step.
        double error = setpoint - input;
        double dInput = input - lastInput;

        double p = kp * error;

        // Anti-windup: accumulate the scaled integral and clamp to output limits.
        integral = clamp(integral + ki * error * resolvedDt, outMin, outMax);

        // Derivative on measurement + unified first-order low-pass (Tf == 0 -> plain).
        double d = (tf / (tf + resolvedDt)) * lastDeriv
                 - (kd / (tf + resolvedDt)) * dInput;

        lastOutput = clamp(p + integral + d, outMin, outMax);

        lastInput = input;
        lastDeriv = d;
        pTerm = p;
        iTerm = integral;
        dTerm = d;
        return lastOutput;
    }

    // ------------------------------------------------------------- configuration
    /** Update gains. Gains must be non-negative; use {@link #setDirection} for sign. */
    public void setTunings(double kp, double ki, double kd) {
        if (kp < 0.0 || ki < 0.0 || kd < 0.0) {
            throw new IllegalArgumentException("gains must be non-negative; use setDirection for sign");
        }
        this.userKp = kp; this.userKi = ki; this.userKd = kd;
        this.kp = sign * kp;
        this.ki = sign * ki;
        this.kd = sign * kd;
    }

    /** Update output limits and re-clamp the integral and last output. */
    public void setLimits(double outMin, double outMax) {
        if (outMin >= outMax) {
            throw new IllegalArgumentException("outMin must be strictly less than outMax");
        }
        this.outMin = outMin;
        this.outMax = outMax;
        this.integral = clamp(integral, outMin, outMax);
        this.lastOutput = clamp(lastOutput, outMin, outMax);
    }

    /** Change the target (safe mid-run; derivative-on-measurement avoids a kick). */
    public void setSetpoint(double setpoint) {
        this.setpoint = setpoint;
    }

    /** Flip the sign of the control action (DIRECT/REVERSE). */
    public void setDirection(Direction direction) {
        this.direction = direction;
        this.sign = direction.sign;
        setTunings(userKp, userKi, userKd);
    }

    /** Set the derivative low-pass time constant Tf (seconds, {@literal >=} 0). */
    public void setDerivativeFilter(double tf) {
        if (tf < 0.0) {
            throw new IllegalArgumentException("derivativeFilter (Tf) must be >= 0");
        }
        this.tf = tf;
    }

    /** Switch AUTOMATIC/MANUAL; re-engaging AUTOMATIC seeds a bumpless start. */
    public void setMode(Mode mode) {
        if (mode == Mode.AUTOMATIC && this.mode == Mode.MANUAL) {
            this.integral = clamp(lastOutput, outMin, outMax);
            this.lastDeriv = 0.0;
            this.initialized = false;
        }
        this.mode = mode;
    }

    /** Manually drive the output (MANUAL mode / bumpless seed). */
    public void setOutput(double value) {
        this.lastOutput = clamp(value, outMin, outMax);
    }

    /** Clear all accumulated state (integral, derivative, timing). */
    public void reset() {
        this.integral = clamp(0.0, outMin, outMax);
        this.lastInput = 0.0;
        this.lastDeriv = 0.0;
        this.lastTime = null;
        this.lastOutput = clamp(0.0, outMin, outMax);
        this.initialized = false;
        this.pTerm = 0.0;
        this.iTerm = integral;
        this.dTerm = 0.0;
    }

    // ------------------------------------------------------------------ getters
    /** Last (P, I, D) contributions as {@code [p, i, d]} for telemetry/tuning. */
    public double[] getComponents() {
        return new double[] { pTerm, iTerm, dTerm };
    }

    public double getOutput() { return lastOutput; }
    public double getIntegral() { return integral; }
    public double getSetpoint() { return setpoint; }
    public Mode getMode() { return mode; }
    public Direction getDirection() { return direction; }
    public double[] getTunings() { return new double[] { userKp, userKi, userKd }; }
    public double[] getLimits() { return new double[] { outMin, outMax }; }
}
