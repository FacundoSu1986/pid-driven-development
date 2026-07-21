// Zero-dependency test runner (no JUnit required).
// Compile & run:  javac *.java && java PIDControllerTest
// Exits non-zero if any assertion fails.

import java.util.function.DoubleSupplier;

public final class PIDControllerTest {

    private static int passed = 0;
    private static int failed = 0;

    public static void main(String[] args) {
        run("anti-windup: integral clamped and recovers in one step", PIDControllerTest::testAntiWindup);
        run("derivative kick: setpoint step produces no spike", PIDControllerTest::testNoKick);
        run("derivative reacts to measurement change", PIDControllerTest::testDerivReacts);
        run("auto and explicit dt agree", PIDControllerTest::testAutoExplicitAgree);
        run("non-positive dt is skipped", PIDControllerTest::testDtGuard);
        run("reverse direction mirrors direct", PIDControllerTest::testDirection);
        run("derivative filter reduces derivative magnitude", PIDControllerTest::testFilter);
        run("bumpless transfer: re-engaging AUTOMATIC holds output", PIDControllerTest::testBumpless);
        run("closed loop drives first-order plant to setpoint", PIDControllerTest::testConvergence);
        run("configuration validation", PIDControllerTest::testValidation);
        run("cross-language numeric parity vector (matches Python & Node)", PIDControllerTest::testParity);

        System.out.println();
        System.out.println(passed + " passed, " + failed + " failed");
        if (failed > 0) System.exit(1);
    }

    // ---- tests -------------------------------------------------------------

    private static void testAntiWindup() {
        PIDController pid = new PIDController(0.0, 1.0, 0.0, 100.0, 0.0, 10.0);
        pid.compute(0.0, 1.0); // baseline
        double out = 0.0;
        for (int i = 0; i < 50; i++) out = pid.compute(0.0, 1.0);
        eq(out, 10.0, "output clamped");
        eq(pid.getComponents()[1], 10.0, "integral clamped");
        eq(pid.compute(200.0, 1.0), 0.0, "recovers in one step");
    }

    private static void testNoKick() {
        PIDController pid = new PIDController(0.0, 0.0, 5.0, 0.0,
                Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY);
        pid.compute(10.0, 1.0);
        pid.setSetpoint(100.0);
        pid.compute(10.0, 1.0);
        eq(pid.getComponents()[2], 0.0, "no derivative spike on setpoint step");
    }

    private static void testDerivReacts() {
        PIDController pid = new PIDController(0.0, 0.0, 5.0, 0.0,
                Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY);
        pid.compute(10.0, 1.0);
        pid.compute(20.0, 1.0);
        eq(pid.getComponents()[2], -50.0, "derivative on measurement change");
    }

    private static void testAutoExplicitAgree() {
        DoubleSupplier fake = new DoubleSupplier() {
            double t = 0.0;
            public double getAsDouble() { t += 0.1; return t; }
        };
        PIDController auto = new PIDController.Builder(1.0, 0.5, 0.1)
                .setpoint(50.0).clock(fake).build();
        PIDController expl = new PIDController.Builder(1.0, 0.5, 0.1)
                .setpoint(50.0).build();
        double[] inputs = { 0, 5, 12, 25, 40, 48, 55, 51 };
        for (double x : inputs) {
            close(auto.compute(x), expl.compute(x, 0.1), 1e-12, "auto vs explicit dt");
        }
    }

    private static void testDtGuard() {
        PIDController pid = new PIDController(1.0, 1.0, 0.0, 10.0, -100.0, 100.0);
        pid.compute(0.0, 1.0);
        double settled = pid.compute(0.0, 1.0);
        eq(pid.compute(0.0, 0.0), settled, "dt == 0 skipped");
        eq(pid.compute(0.0, -0.5), settled, "dt < 0 skipped");
    }

    private static void testDirection() {
        PIDController direct = new PIDController(2.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        PIDController reverse = new PIDController.Builder(2.0, 0.0, 0.0)
                .setpoint(0.0).limits(-100.0, 100.0)
                .direction(PIDController.Direction.REVERSE).build();
        eq(direct.compute(5.0, 1.0), -10.0, "direct");
        eq(reverse.compute(5.0, 1.0), 10.0, "reverse");
    }

    private static void testFilter() {
        PIDController unf = new PIDController(0.0, 0.0, 5.0);
        PIDController fil = new PIDController.Builder(0.0, 0.0, 5.0)
                .derivativeFilter(1.0).build();
        for (PIDController pid : new PIDController[] { unf, fil }) {
            pid.compute(0.0, 1.0);
            pid.compute(10.0, 1.0);
        }
        eq(unf.getComponents()[2], -50.0, "unfiltered derivative");
        eq(fil.getComponents()[2], -25.0, "filtered derivative");
    }

    private static void testBumpless() {
        PIDController pid = new PIDController.Builder(1.0, 0.0, 0.0)
                .setpoint(10.0).limits(0.0, 100.0)
                .mode(PIDController.Mode.MANUAL).build();
        pid.setOutput(40.0);
        eq(pid.compute(10.0, 1.0), 40.0, "manual hold");
        pid.setMode(PIDController.Mode.AUTOMATIC);
        eq(pid.compute(10.0, 1.0), 40.0, "bumpless re-engage");
    }

    private static void testConvergence() {
        PIDController pid = new PIDController(1.0, 0.5, 0.0, 50.0, 0.0, 100.0);
        double m = 0.0, dt = 0.1, tau = 5.0, gain = 2.0;
        for (int i = 0; i < 3000; i++) {
            double u = pid.compute(m, dt);
            m += dt * (gain * u - m) / tau;
        }
        check(Math.abs(m - 50.0) < 1.0, "converged near setpoint, got " + m);
    }

    private static void testValidation() {
        boolean threwGain = false, threwLimits = false;
        try { new PIDController(-1.0, 0.0, 0.0); } catch (IllegalArgumentException e) { threwGain = true; }
        try { new PIDController(1.0, 0.0, 0.0, 0.0, 10.0, 5.0); } catch (IllegalArgumentException e) { threwLimits = true; }
        check(threwGain, "negative gain rejected");
        check(threwLimits, "inverted limits rejected");
    }

    private static void testParity() {
        PIDController pid = new PIDController.Builder(1.0, 0.5, 0.1)
                .setpoint(50.0).limits(0.0, 100.0).derivativeFilter(0.5).build();
        double[] inputs = { 0.0, 5.0, 12.0, 22.0, 33.0, 41.0, 47.0, 50.0, 52.0, 51.0 };
        double[] expected = {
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
        };
        for (int i = 0; i < inputs.length; i++) {
            eq(pid.compute(inputs[i], 0.1), expected[i], "parity[" + i + "]");
        }
    }

    // ---- tiny assertion framework -----------------------------------------

    private interface Test { void run() throws Exception; }

    private static void run(String name, Test t) {
        try {
            t.run();
            passed++;
            System.out.println("  ok   - " + name);
        } catch (Throwable e) {
            failed++;
            System.out.println("  FAIL - " + name + " : " + e.getMessage());
        }
    }

    private static void check(boolean cond, String msg) {
        if (!cond) throw new AssertionError(msg);
    }

    private static void eq(double actual, double expected, String msg) {
        if (actual != expected) {
            throw new AssertionError(msg + " (expected=" + expected + " actual=" + actual + ")");
        }
    }

    private static void close(double a, double b, double eps, String msg) {
        if (Math.abs(a - b) > eps) {
            throw new AssertionError(msg + " (a=" + a + " b=" + b + ")");
        }
    }
}
