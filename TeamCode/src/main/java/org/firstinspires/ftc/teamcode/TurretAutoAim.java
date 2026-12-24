package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TurretAutoAim {
    public static double TARGET_X = 57.31;
    public static double TARGET_Y = 71.89;

    public static double MIN_DEG = -180;
    public static double MAX_DEG = 180;
    public double robotRotate(Pose robot) {
        double hiveDeg = Math.toDegrees(Math.atan2(TARGET_Y - robot.y(), TARGET_X - robot.x()));
        double target = hiveDeg - Math.toDegrees(robot.heading());
        while (target > 180) target -= 360;
        while (target < -180) target += 360;
        return Math.max(MIN_DEG, Math.min(MAX_DEG, target));
    }
}
