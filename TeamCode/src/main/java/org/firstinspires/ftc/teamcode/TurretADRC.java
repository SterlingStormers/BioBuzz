package org.firstinspires.ftc.teamcode;

public class TurretADRC {
    private final double b0;
    private final double omega_c;
    private final double omega_o;

    private double z1;
    private double z2;
    private double z3;
    private double lastEffort;

    public TurretADRC(double b0, double omega_c, double omega_o) {
        this.b0 = b0;
        this.omega_c = omega_c;
        this.omega_o = omega_o;
        reset();
    }

    public double process(double target, double measured, double dt) {
        double beta1 = 3 * omega_o;
        double beta2 = 3 * omega_o * omega_o;
        double beta3 = omega_o * omega_o * omega_o;

        double e = z1 - measured;
        z1 += dt * (z2 - beta1 * e);
        z2 += dt * (z3 + b0 * lastEffort - beta2 * e);
        z3 += dt * (-beta3 * e);

        double kp = omega_c * omega_c;
        double kd = 2 * omega_c;
        double effort = (kp * (target - z1) - kd * z2 - z3) / b0;

        lastEffort = effort;
        return effort;
    }

    public void reset() {
        z1 = 0;
        z2 = 0;
        z3 = 0;
        lastEffort = 0;
    }

    public double getPosition() { return z1; }
    public double getVelocity() { return z2; }
    public double getDisturbance() { return z3; }
}