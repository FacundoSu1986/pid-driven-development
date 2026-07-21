# PID Controller — Reference Library (Python · Node.js · Java)

A production-grade PID controller implemented symmetrically in three languages.
Behaviour is identical across all three (verified by a shared numeric parity
vector); only the naming follows each language's conventions.

This library is the concrete artifact behind the `pid-driven-development` skill:
the same feedback-control principles the skill teaches for *code*, implemented
faithfully for *machines*.

---

## The algorithm

Positional (parallel) PID with proportional-on-error, derivative-on-measurement,
a clamped integral accumulator, and an optional derivative low-pass filter.

Per sample, with `error = setpoint − input` and `dInput = input − lastInput`:

```
P = Kp · error                                    # proportional (on error)

integral += Ki · error · dt                       # accumulate the SCALED term
integral  = clamp(integral, outMin, outMax)       # ← ANTI-WINDUP (clamping)

D = (Tf/(Tf+dt))·lastD − (Kd/(Tf+dt))·dInput      # derivative on MEASUREMENT + LPF

output = clamp(P + integral + D, outMin, outMax)
```

- **Anti-windup.** The integral is pre-scaled by `Ki` (so changing `Ki` at
  runtime is bumpless) and clamped to the output limits every step, so it can
  never grow past what would saturate the actuator.
- **No derivative kick.** The derivative uses `−dInput` (the measurement),
  never `d(error)/dt`, so a setpoint step does not produce a spike. With
  `Tf = 0` the filtered form degenerates to the plain `−Kd·dInput/dt`.
- **Dynamic time.** `compute(input)` measures `dt` from a high-resolution
  monotonic clock; `compute(input, dt)` takes an explicit `dt`. `dt ≤ 0`
  (stalled / non-monotonic clock) skips the update and returns the last output,
  avoiding a divide-by-zero and a derivative spike. The very first sample seeds
  its baseline and emits a clamped proportional-only action.
- **Direction / mode.** DIRECT/REVERSE flips the sign of the control action.
  AUTOMATIC/MANUAL supports bumpless re-engagement (the integral is seeded with
  the current output when switching back to AUTOMATIC).

---

## Symmetric API

| Behaviour | Python | Node.js / Java |
|---|---|---|
| Construct | `PIDController(kp, ki, kd, *, setpoint, out_min, out_max, direction, derivative_filter, mode, clock)` | `new PIDController(kp, ki, kd, {options})` / `new PIDController.Builder(...)…build()` |
| Step | `compute(input, dt=None)` | `compute(input, dt?)` |
| Retune | `set_tunings(kp, ki, kd)` | `setTunings(...)` |
| Limits | `set_limits(min, max)` | `setLimits(...)` |
| Setpoint | `set_setpoint(sp)` | `setSetpoint(sp)` |
| Direction | `set_direction(dir)` | `setDirection(dir)` |
| Deriv. filter | `set_derivative_filter(tf)` | `setDerivativeFilter(tf)` |
| Mode | `set_mode(mode)` | `setMode(mode)` |
| Manual output | `set_output(v)` | `setOutput(v)` |
| Reset | `reset()` | `reset()` |
| Telemetry | `get_components()` → `(p, i, d)` | `getComponents()` |

Gains are validated non-negative (use direction for sign); limits must satisfy
`min < max`; `Tf ≥ 0`.

## High-precision time source per language

| Language | Default clock (seconds) | Injectable for tests |
|---|---|---|
| Python | `time.perf_counter()` | `clock=` constructor arg |
| Node.js | `process.hrtime.bigint()` → s (fallback `performance.now()`) | `clock` option |
| Java | `System.nanoTime() / 1e9` | `Builder.clock(DoubleSupplier)` |

---

## Quickstart

**Python**
```python
from pid_controller import PIDController
pid = PIDController(1.0, 0.5, 0.05, setpoint=75.0, out_min=0.0, out_max=100.0)
u = pid.compute(measurement)          # dt from the clock
u = pid.compute(measurement, dt=0.1)  # or an explicit dt
```

**Node.js**
```javascript
const { PIDController } = require('./PIDController');
const pid = new PIDController(1.0, 0.5, 0.05, { setpoint: 75, outMin: 0, outMax: 100 });
const u = pid.compute(measurement, 0.1);
```

**Java**
```java
PIDController pid = new PIDController.Builder(1.0, 0.5, 0.05)
        .setpoint(75).limits(0, 100).build();
double u = pid.compute(measurement, 0.1);
```

---

## Running the tests

| Language | Command | Deps |
|---|---|---|
| Python | `cd python && python -m unittest -v` | none (stdlib) |
| Node.js | `cd nodejs && node --test` | none (built-in) |
| Java | `cd java && javac *.java && java PIDControllerTest` | none (needs a JDK) |

Smoke tests: `python example.py`, `node example.js`, `java Example`.

## Cross-language parity

All three suites assert the same vector for the identical scenario
(`kp=1.0, ki=0.5, kd=0.1, setpoint=50, limits=[0,100], Tf=0.5`, `dt=0.1`,
inputs `[0,5,12,22,33,41,47,50,52,51]`). Python and Node.js match this vector
**bit-for-bit** (`assert.strictEqual`); the Java suite embeds the same constants.
Regenerate it from the canonical Python reference with:

```bash
python - <<'PY'
from pid_controller import PIDController
pid = PIDController(1.0, 0.5, 0.1, setpoint=50.0, out_min=0.0, out_max=100.0, derivative_filter=0.5)
for x in [0,5,12,22,33,41,47,50,52,51]:
    print(repr(pid.compute(x, dt=0.1)))
PY
```
