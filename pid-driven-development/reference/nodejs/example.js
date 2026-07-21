'use strict';
// Dry-run smoke test: how an orchestrator would drive the PID Skill.
const { PIDController } = require('./PIDController');

const pid = new PIDController(1.0, 0.5, 0.05, { setpoint: 75.0, outMin: 0.0, outMax: 100.0 });
let measurement = 20.0;
for (let i = 0; i < 6; i++) { // first-order plant, fixed dt=0.1s: measurement climbs toward 75
  measurement += 0.1 * (2.0 * pid.compute(measurement, 0.1) - measurement) / 5.0;
  console.log(`measurement=${measurement.toFixed(2)}  output=${pid.output.toFixed(2)}`);
}
