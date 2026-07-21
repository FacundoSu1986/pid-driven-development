// Dry-run smoke test: how an orchestrator would drive the PID Skill.
// Compile & run:  javac *.java && java Example
public final class Example {
    public static void main(String[] args) {
        PIDController pid = new PIDController(1.0, 0.5, 0.05, 75.0, 0.0, 100.0);
        double measurement = 20.0;
        for (int i = 0; i < 6; i++) { // first-order plant, fixed dt=0.1s: climbs toward 75
            measurement += 0.1 * (2.0 * pid.compute(measurement, 0.1) - measurement) / 5.0;
            System.out.printf("measurement=%6.2f  output=%6.2f%n", measurement, pid.getOutput());
        }
    }
}
