"""Dry-run smoke test: how an orchestrator would drive the PID Skill."""
from pid_controller import PIDController

pid = PIDController(1.0, 0.5, 0.05, setpoint=75.0, out_min=0.0, out_max=100.0)
measurement = 20.0
for _ in range(6):  # first-order plant, fixed dt=0.1s: measurement climbs toward 75
    measurement += 0.1 * (2.0 * pid.compute(measurement, dt=0.1) - measurement) / 5.0
    print(f"measurement={measurement:6.2f}  output={pid.output:6.2f}")
