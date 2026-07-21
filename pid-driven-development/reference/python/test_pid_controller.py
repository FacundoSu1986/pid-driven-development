"""Zero-dependency test suite for pid_controller (stdlib unittest).

Run:  python -m unittest -v
"""

import unittest

from pid_controller import Direction, Mode, PIDController


class FakeClock:
    """Deterministic monotonic clock: advances by a fixed step per call."""

    def __init__(self, start: float = 0.0, step: float = 0.1) -> None:
        self.t = start
        self.step = step

    def __call__(self) -> float:
        self.t += self.step
        return self.t


class TestAntiWindup(unittest.TestCase):
    def test_integral_is_clamped_and_recovers_in_one_step(self):
        # Pure integral, tight limits, huge sustained error.
        pid = PIDController(0.0, 1.0, 0.0, setpoint=100.0, out_min=0.0, out_max=10.0)
        pid.compute(0.0, dt=1.0)  # baseline

        for _ in range(50):
            out = pid.compute(0.0, dt=1.0)
        # Without anti-windup the integral would be ~5000; clamped it stays at 10.
        self.assertEqual(out, 10.0)
        _, i_term, _ = pid.get_components()
        self.assertEqual(i_term, 10.0)

        # Reverse the error: a wound-up integral would take ~50 steps to unwind.
        # Clamped, it recovers in a single step.
        out = pid.compute(200.0, dt=1.0)
        self.assertEqual(out, 0.0)


class TestDerivativeKick(unittest.TestCase):
    def test_setpoint_step_produces_no_derivative_spike(self):
        pid = PIDController(0.0, 0.0, 5.0, setpoint=0.0)
        pid.compute(10.0, dt=1.0)          # baseline, last_input = 10
        pid.set_setpoint(100.0)            # large setpoint step
        pid.compute(10.0, dt=1.0)          # measurement unchanged
        _, _, d_term = pid.get_components()
        # Derivative-on-error would spike to ~ kd * 100 = 500; on-measurement it is 0.
        self.assertEqual(d_term, 0.0)

    def test_derivative_reacts_to_measurement_change(self):
        pid = PIDController(0.0, 0.0, 5.0, setpoint=0.0)
        pid.compute(10.0, dt=1.0)
        pid.compute(20.0, dt=1.0)          # measurement moves +10 over dt=1
        _, _, d_term = pid.get_components()
        self.assertEqual(d_term, -50.0)    # -kd * d_input / dt


class TestTimeHandling(unittest.TestCase):
    def test_auto_and_explicit_dt_agree(self):
        auto = PIDController(1.0, 0.5, 0.1, setpoint=50.0, clock=FakeClock(step=0.1))
        expl = PIDController(1.0, 0.5, 0.1, setpoint=50.0)
        inputs = [0.0, 5.0, 12.0, 25.0, 40.0, 48.0, 55.0, 51.0]
        for x in inputs:
            a = auto.compute(x)          # dt measured from the fake clock (0.1)
            e = expl.compute(x, dt=0.1)  # dt supplied explicitly
            self.assertAlmostEqual(a, e, places=12)

    def test_non_positive_dt_is_skipped(self):
        pid = PIDController(1.0, 1.0, 0.0, setpoint=10.0, out_min=-100, out_max=100)
        pid.compute(0.0, dt=1.0)         # baseline
        settled = pid.compute(0.0, dt=1.0)
        before = pid.get_components()
        self.assertEqual(pid.compute(0.0, dt=0.0), settled)    # stalled clock
        self.assertEqual(pid.compute(0.0, dt=-0.5), settled)   # non-monotonic
        self.assertEqual(pid.get_components(), before)         # state untouched


class TestDirection(unittest.TestCase):
    def test_reverse_is_mirror_of_direct(self):
        direct = PIDController(2.0, 0.0, 0.0, setpoint=0.0, out_min=-100, out_max=100)
        reverse = PIDController(2.0, 0.0, 0.0, setpoint=0.0, out_min=-100, out_max=100,
                                direction=Direction.REVERSE)
        d = direct.compute(5.0, dt=1.0)
        r = reverse.compute(5.0, dt=1.0)
        self.assertEqual(d, -10.0)
        self.assertEqual(r, 10.0)


class TestDerivativeFilter(unittest.TestCase):
    def test_filter_reduces_derivative_magnitude(self):
        unfiltered = PIDController(0.0, 0.0, 5.0, derivative_filter=0.0)
        filtered = PIDController(0.0, 0.0, 5.0, derivative_filter=1.0)
        for pid in (unfiltered, filtered):
            pid.compute(0.0, dt=1.0)
            pid.compute(10.0, dt=1.0)
        _, _, d_unf = unfiltered.get_components()
        _, _, d_fil = filtered.get_components()
        self.assertEqual(d_unf, -50.0)
        self.assertEqual(d_fil, -25.0)             # (Tf/(Tf+dt)) * 0 - (kd/(Tf+dt)) * 10
        self.assertLess(abs(d_fil), abs(d_unf))


class TestBumplessTransfer(unittest.TestCase):
    def test_reengaging_automatic_holds_output(self):
        pid = PIDController(1.0, 0.0, 0.0, setpoint=10.0, out_min=0.0, out_max=100.0,
                            mode=Mode.MANUAL)
        pid.set_output(40.0)
        self.assertEqual(pid.compute(10.0, dt=1.0), 40.0)  # manual hold
        pid.set_mode(Mode.AUTOMATIC)
        # First automatic sample must not jump away from the manual output.
        self.assertEqual(pid.compute(10.0, dt=1.0), 40.0)


class TestClosedLoopConvergence(unittest.TestCase):
    def test_drives_first_order_plant_to_setpoint(self):
        pid = PIDController(1.0, 0.5, 0.0, setpoint=50.0, out_min=0.0, out_max=100.0)
        measurement, dt, tau, gain = 0.0, 0.1, 5.0, 2.0
        for _ in range(3000):
            u = pid.compute(measurement, dt=dt)
            measurement += dt * (gain * u - measurement) / tau  # dm/dt = (K*u - m)/tau
        self.assertLess(abs(measurement - 50.0), 1.0)


class TestConfiguration(unittest.TestCase):
    def test_gains_must_be_non_negative(self):
        with self.assertRaises(ValueError):
            PIDController(-1.0, 0.0, 0.0)

    def test_limits_must_be_ordered(self):
        with self.assertRaises(ValueError):
            PIDController(1.0, 0.0, 0.0, out_min=10.0, out_max=5.0)

    def test_set_limits_reclamps_integral(self):
        pid = PIDController(0.0, 1.0, 0.0, setpoint=100.0, out_min=0.0, out_max=1000.0)
        pid.compute(0.0, dt=1.0)
        for _ in range(5):
            pid.compute(0.0, dt=1.0)     # integral winds up toward 500
        pid.set_limits(0.0, 10.0)        # tighten limits
        self.assertLessEqual(pid.integral, 10.0)


if __name__ == "__main__":
    unittest.main()
