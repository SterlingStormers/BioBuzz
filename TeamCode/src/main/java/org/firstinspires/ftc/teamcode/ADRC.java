package org.firstinspires.ftc.teamcode;

public class ADRC {
    private final double b0;
    private final double omega_c;
    private final double omega_o;
    private double estPos;
    private double estVel;
    private double estForce;
    private double lastEffort;

    public ADRC(double b0, double omega_c, double omega_o) {
        this.b0 = b0;
        this.omega_c = omega_c;
        this.omega_o = omega_o;
        reset();
    }

    public double process(double target, double current, double dt) {
        double posFixGain = 3 * omega_o;
        double velFixGain = 3 * omega_o * omega_o;
        double forceFixGain = omega_o * omega_o * omega_o;

        double guessError = estPos - current;
        estPos += dt * (estVel - posFixGain * guessError);
        estVel += dt * (estForce + b0 * lastEffort - velFixGain * guessError);
        estForce += dt * (-forceFixGain * guessError);

        double kp = omega_c * omega_c;
        double kd = 2 * omega_c;
        double effort = (kp * (target - estPos) - kd * estVel - estForce) / b0;

        lastEffort = effort;
        return effort;
    }

    public void reset() {
        estPos = 0;
        estVel = 0;
        estForce = 0;
        lastEffort = 0;
    }

    public double getPosition() { return estPos; }
    public double getVelocity() { return estVel; }
    public double getDisturbance() { return estForce; }
}
