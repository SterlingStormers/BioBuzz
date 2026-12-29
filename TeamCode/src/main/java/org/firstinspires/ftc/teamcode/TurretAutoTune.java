package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name = "Turret ADRC Autotune")
public class TurretAutoTune extends LinearOpMode {
    private DcMotorEx turretMotor;
    private static final double TICKS_TO_DEGREES = 360.0 / 1478.675;
    private static final double EFFORT_LIMIT = 0.7;
    private static final double TEST_TARGET = 60.0;

    private static final double MAX_ANGLE = 180.0;
    private static final double MIN_ANGLE = -180.0;

    @Override
    public void runOpMode() {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret_motor");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Autotuner v2 ready. Position turret at 0°. Press START.");
        telemetry.update();
        waitForStart();

        // Step 1: Measure b0
        telemetry.addLine("Measuring b0...");
        telemetry.update();
        double b0 = measureB0();
        telemetry.addData("Measured b0", "%.1f", b0);
        telemetry.update();
        returnToZero();

        // STAGE 1: Coarse grid (9 combos)
        telemetry.addLine("Stage 1: Coarse grid...");
        telemetry.update();

        double[] coarseWC = {3, 8, 15};
        double[] coarseWO = {15, 40, 80};

        double bestCost = Double.MAX_VALUE;
        double bestWC = 5;
        double bestWO = 20;

        for (double wc : coarseWC) {
            for (double wo : coarseWO) {
                if (!opModeIsActive()) break;
                telemetry.addData("Coarse", "wc=%.0f wo=%.0f best=%.2f", wc, wo, bestCost);
                telemetry.update();

                double cost = testParameters(b0, wc, wo, bestCost * 1.5);
                if (cost < bestCost) {
                    bestCost = cost;
                    bestWC = wc;
                    bestWO = wo;
                }
                returnToZero();
            }
        }

        telemetry.addData("Stage 1 best", "wc=%.1f wo=%.1f cost=%.2f", bestWC, bestWO, bestCost);
        telemetry.update();
        sleep(1500);

        // STAGE 2: Fine grid around best (9 combos)
        telemetry.addLine("Stage 2: Fine grid...");
        telemetry.update();

        double[] fineWCDeltas = {-2, 0, 2};
        double[] fineWODeltas = {-10, 0, 10};

        bestCost = Double.MAX_VALUE;

        for (double dwc : fineWCDeltas) {
            for (double dwo : fineWODeltas) {
                if (!opModeIsActive()) break;
                double wc = Math.max(1, bestWC + dwc);
                double wo = Math.max(5, bestWO + dwo);

                telemetry.addData("Fine", "wc=%.1f wo=%.1f best=%.2f", wc, wo, bestCost);
                telemetry.update();

                double cost = testParameters(b0, wc, wo, bestCost * 1.5);
                if (cost < bestCost) {
                    bestCost = cost;
                    bestWC = wc;
                    bestWO = wo;
                }
                returnToZero();
            }
        }

        // Report
        while (opModeIsActive()) {
            telemetry.addLine("=== FINAL AUTOTUNE RESULTS ===");
            telemetry.addData("b0", "%.1f", b0);
            telemetry.addData("omega_c", "%.1f", bestWC);
            telemetry.addData("omega_o", "%.1f", bestWO);
            telemetry.addData("Final cost", "%.2f", bestCost);
            telemetry.addLine("");
            telemetry.addLine("Copy into ADRC constructor.");
            telemetry.update();
            sleep(500);
        }
    }

    private double getCurrentAngle() {
        return turretMotor.getCurrentPosition() * TICKS_TO_DEGREES;
    }

    private boolean safetyCheck() {
        double angle = getCurrentAngle();
        if (angle > MAX_ANGLE || angle < MIN_ANGLE) {
            turretMotor.setPower(0);
            return false;
        }
        return true;
    }

    private double measureB0() {
        double testPower = 0.3;
        turretMotor.setPower(testPower);

        double startTime = System.nanoTime() / 1e9;
        double lastAngle = getCurrentAngle();
        double lastTime = startTime;
        double maxVel = 0;

        while (opModeIsActive() && System.nanoTime() / 1e9 - startTime < 0.25) {
            if (!safetyCheck()) return 0;
            double currentTime = System.nanoTime() / 1e9;
            double currentAngle = getCurrentAngle();
            double dt = currentTime - lastTime;
            if (dt > 0.005) {
                double vel = (currentAngle - lastAngle) / dt;
                if (Math.abs(vel) > Math.abs(maxVel)) maxVel = Math.abs(vel);
                lastAngle = currentAngle;
                lastTime = currentTime;
            }
            sleep(5);
        }

        turretMotor.setPower(0);
        sleep(500);
        return (maxVel / 0.25) / testPower;
    }

    /** Tests combo with forward step + reverse step. Returns total cost. */
    private double testParameters(double b0, double omegaC, double omegaO, double costLimit) {
        double forwardCost = runStep(b0, omegaC, omegaO, TEST_TARGET, costLimit);
        if (forwardCost >= costLimit) return forwardCost;
        double reverseCost = runStep(b0, omegaC, omegaO, 0.0, costLimit - forwardCost);
        return forwardCost + reverseCost;
    }

    private double runStep(double b0, double omegaC, double omegaO, double target, double abortThreshold) {
        ADRC adrc = new ADRC(b0, omegaC, omegaO);
        long startMillis = System.currentTimeMillis();
        double lastTime = System.nanoTime() / 1e9;

        double maxOvershoot = 0;
        boolean settled = false;
        long settleStart = 0;
        double totalError = 0;
        int sampleCount = 0;

        while (opModeIsActive() && System.currentTimeMillis() - startMillis < 2000) {
            if (!safetyCheck()) return 999;
            double currentTime = System.nanoTime() / 1e9;
            double dt = currentTime - lastTime;
            lastTime = currentTime;

            double currentAngle = getCurrentAngle();
            double effort = adrc.process(target, currentAngle, dt);
            effort = Math.max(-EFFORT_LIMIT, Math.min(EFFORT_LIMIT, effort));
            turretMotor.setPower(effort);

            double error = Math.abs(currentAngle - target);
            totalError += error;
            sampleCount++;

            double overshoot = (target >= currentAngle) ? 0 : (currentAngle - target);
            if (target < currentAngle) overshoot = Math.abs(currentAngle - target) - Math.abs(target);
            if (overshoot > maxOvershoot) maxOvershoot = overshoot;

            // Early abort if clearly worse than best
            double runningCost = (System.currentTimeMillis() - startMillis) / 1000.0 + maxOvershoot * 0.1;
            if (runningCost > abortThreshold) {
                turretMotor.setPower(0);
                return runningCost;
            }

            // Settled?
            if (error < 2.0) {
                if (!settled) { settled = true; settleStart = System.currentTimeMillis(); }
                if (System.currentTimeMillis() - settleStart > 300) break;
            } else {
                settled = false;
            }

            sleep(10);
        }

        turretMotor.setPower(0);
        double settlingTime = (System.currentTimeMillis() - startMillis) / 1000.0;
        double avgError = sampleCount > 0 ? totalError / sampleCount : 100;
        return settlingTime + maxOvershoot * 0.1 + avgError * 0.05;
    }

    private void returnToZero() {
        long startMillis = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - startMillis < 2500) {
            double currentAngle = getCurrentAngle();
            if (Math.abs(currentAngle) < 2) break;
            double power = Math.max(-0.3, Math.min(0.3, -currentAngle * 0.005));
            turretMotor.setPower(power);
            sleep(10);
        }
        turretMotor.setPower(0);
        sleep(500);
    }
}