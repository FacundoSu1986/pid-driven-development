"""Production-grade PID controller.

A discrete Proportional-Integral-Derivative controller designed to survive the
real world: it protects against **integral windup** (the integral term is
pre-scaled and clamped to the output limits) and against **derivative kick**
(the derivative acts on the *measurement*, not on the error, so a setpoint step
does not produce a spike). Time (``dt``) is handled dynamically from a
high-resolution monotonic clock, or supplied explicitly for fixed-step loops
and deterministic tests.

The public API is intentionally symmetric with the Node.js and Java ports that
ship alongside this file; only the naming follows each language's conventions
(``snake_case`` here, ``camelCase`` there).
"""

from __future__ import annotations

import time
from enum import Enum
from typing import Callable, Optional, Tuple

__all__ = ["Direction", "Mode", "PIDController"]


class Direction(Enum):
    """Sign of the control action.

    DIRECT: output rises when the measurement is below the setpoint (heating).
    REVERSE: output rises when the measurement is above the setpoint (cooling).
    """

    DIRECT = 1
    REVERSE = -1


class Mode(Enum):
    """Controller engagement mode."""

    AUTOMATIC = "AUTOMATIC"  # PID computes the output
    MANUAL = "MANUAL"        # output is held / driven by ``set_output``


def _clamp(value: float, low: float, high: float) -> float:
    if value > high:
        return high
    if value < low:
        return low
    return value


class PIDController:
    """A single-loop PID controller with anti-windup and derivative filtering.

    Args:
        kp: Proportional gain (>= 0).
        ki: Integral gain (>= 0), in units of output per (error * second).
        kd: Derivative gain (>= 0), in units of output per (error / second).
        setpoint: Target value for the process variable.
        out_min: Lower output limit (also bounds the integral term).
        out_max: Upper output limit (also bounds the integral term).
        direction: DIRECT or REVERSE control action.
        derivative_filter: Time constant ``Tf`` (seconds) of the first-order
            low-pass filter on the derivative term. ``0`` disables filtering.
        mode: AUTOMATIC (compute) or MANUAL (hold).
        clock: Zero-arg callable returning monotonically increasing seconds.
            Injectable for tests; defaults to ``time.perf_counter``.
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        *,
        setpoint: float = 0.0,
        out_min: float = float("-inf"),
        out_max: float = float("inf"),
        direction: Direction = Direction.DIRECT,
        derivative_filter: float = 0.0,
        mode: Mode = Mode.AUTOMATIC,
        clock: Callable[[], float] = time.perf_counter,
    ) -> None:
        if out_min >= out_max:
            raise ValueError("out_min must be strictly less than out_max")
        if derivative_filter < 0.0:
            raise ValueError("derivative_filter (Tf) must be >= 0")

        self._clock = clock
        self._out_min = float(out_min)
        self._out_max = float(out_max)
        self._setpoint = float(setpoint)
        self._tf = float(derivative_filter)
        self._mode = mode
        self._sign = direction.value
        self._direction = direction

        # Effective (direction-signed) gains are what the math actually uses.
        self._kp = 0.0
        self._ki = 0.0
        self._kd = 0.0
        self.set_tunings(kp, ki, kd)

        # Internal state.
        self._integral = _clamp(0.0, self._out_min, self._out_max)
        self._last_input = 0.0
        self._last_deriv = 0.0            # filtered derivative term (D)
        self._last_time: Optional[float] = None
        self._last_output = _clamp(0.0, self._out_min, self._out_max)
        self._initialized = False        # do we have a valid measurement baseline?

        # Telemetry for get_components().
        self._p_term = 0.0
        self._i_term = self._integral
        self._d_term = 0.0

    # ----------------------------------------------------------------- compute
    def compute(self, input_value: float, dt: Optional[float] = None) -> float:
        """Advance the controller by one step and return the clamped output.

        Args:
            input_value: Current process variable (the measurement).
            dt: Elapsed time in seconds. If ``None``, it is measured from the
                injected clock. If ``dt <= 0`` (clock stalled / non-monotonic
                tick) the update is skipped and the last output is returned,
                which avoids a divide-by-zero and a derivative spike.

        Returns:
            The new output, clamped to ``[out_min, out_max]``.
        """
        if self._mode is Mode.MANUAL:
            return self._last_output

        # --- Resolve dt -----------------------------------------------------
        if dt is None:
            now = self._clock()
            resolved_dt = None if self._last_time is None else now - self._last_time
            self._last_time = now
        else:
            resolved_dt = float(dt)

        # --- First sample / re-engage: establish a baseline, emit P-only ----
        # We cannot form a derivative or integrate a meaningful step without a
        # prior measurement, so the first sample seeds state and returns the
        # (clamped) proportional action on top of the current integral seed.
        if not self._initialized or resolved_dt is None:
            self._last_input = float(input_value)
            self._initialized = True
            error = self._setpoint - input_value
            self._p_term = self._kp * error
            self._i_term = self._integral
            self._d_term = 0.0
            output = _clamp(self._p_term + self._integral, self._out_min, self._out_max)
            self._last_output = output
            return output

        # --- Stability guard: stalled or non-monotonic clock ----------------
        if resolved_dt <= 0.0:
            return self._last_output

        # --- Standard PID step ----------------------------------------------
        error = self._setpoint - input_value
        d_input = input_value - self._last_input

        # Proportional (on error).
        p = self._kp * error

        # Integral: accumulate the *scaled* term and clamp to the output range.
        # Pre-scaling by ki makes on-the-fly ki changes bumpless; clamping to
        # the output limits is the anti-windup mechanism.
        self._integral = _clamp(
            self._integral + self._ki * error * resolved_dt,
            self._out_min,
            self._out_max,
        )

        # Derivative on measurement with a unified first-order low-pass filter.
        # Tf == 0 degenerates to the plain derivative -kd * d_input / dt.
        d = (self._tf / (self._tf + resolved_dt)) * self._last_deriv \
            - (self._kd / (self._tf + resolved_dt)) * d_input

        output = _clamp(p + self._integral + d, self._out_min, self._out_max)

        # Persist state.
        self._last_input = float(input_value)
        self._last_deriv = d
        self._last_output = output
        self._p_term, self._i_term, self._d_term = p, self._integral, d
        return output

    # ------------------------------------------------------------- configuration
    def set_tunings(self, kp: float, ki: float, kd: float) -> None:
        """Update the gains. Gains must be non-negative; use direction for sign."""
        if kp < 0.0 or ki < 0.0 or kd < 0.0:
            raise ValueError("gains must be non-negative; use set_direction for sign")
        self._user_kp, self._user_ki, self._user_kd = float(kp), float(ki), float(kd)
        self._kp = self._sign * self._user_kp
        self._ki = self._sign * self._user_ki
        self._kd = self._sign * self._user_kd

    def set_limits(self, out_min: float, out_max: float) -> None:
        """Update output limits and re-clamp the integral and last output."""
        if out_min >= out_max:
            raise ValueError("out_min must be strictly less than out_max")
        self._out_min, self._out_max = float(out_min), float(out_max)
        self._integral = _clamp(self._integral, self._out_min, self._out_max)
        self._last_output = _clamp(self._last_output, self._out_min, self._out_max)

    def set_setpoint(self, setpoint: float) -> None:
        """Change the target. Safe mid-run: derivative-on-measurement avoids a kick."""
        self._setpoint = float(setpoint)

    def set_direction(self, direction: Direction) -> None:
        """Flip the sign of the control action (DIRECT/REVERSE)."""
        self._sign = direction.value
        self._direction = direction
        self.set_tunings(self._user_kp, self._user_ki, self._user_kd)

    def set_derivative_filter(self, tf: float) -> None:
        """Set the derivative low-pass time constant ``Tf`` (seconds, >= 0)."""
        if tf < 0.0:
            raise ValueError("derivative_filter (Tf) must be >= 0")
        self._tf = float(tf)

    def set_mode(self, mode: Mode) -> None:
        """Switch AUTOMATIC/MANUAL. Re-engaging AUTOMATIC seeds a bumpless start."""
        if mode is Mode.AUTOMATIC and self._mode is Mode.MANUAL:
            # Seed the integral with the current output and drop the stale
            # baseline so the next compute re-establishes it without a jump.
            self._integral = _clamp(self._last_output, self._out_min, self._out_max)
            self._last_deriv = 0.0
            self._initialized = False
        self._mode = mode

    def set_output(self, value: float) -> None:
        """Manually drive the output (used in MANUAL mode and for bumpless seeding)."""
        self._last_output = _clamp(float(value), self._out_min, self._out_max)

    def reset(self) -> None:
        """Clear all accumulated state (integral, derivative, timing)."""
        self._integral = _clamp(0.0, self._out_min, self._out_max)
        self._last_input = 0.0
        self._last_deriv = 0.0
        self._last_time = None
        self._last_output = _clamp(0.0, self._out_min, self._out_max)
        self._initialized = False
        self._p_term = 0.0
        self._i_term = self._integral
        self._d_term = 0.0

    # ------------------------------------------------------------------ getters
    def get_components(self) -> Tuple[float, float, float]:
        """Return the last (P, I, D) contributions for telemetry/tuning."""
        return (self._p_term, self._i_term, self._d_term)

    @property
    def output(self) -> float:
        return self._last_output

    @property
    def integral(self) -> float:
        """Current value of the (clamped) integral accumulator."""
        return self._integral

    @property
    def setpoint(self) -> float:
        return self._setpoint

    @property
    def mode(self) -> Mode:
        return self._mode

    @property
    def tunings(self) -> Tuple[float, float, float]:
        return (self._user_kp, self._user_ki, self._user_kd)

    @property
    def limits(self) -> Tuple[float, float]:
        return (self._out_min, self._out_max)
