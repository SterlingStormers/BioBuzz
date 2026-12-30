package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;


import org.firstinspires.ftc.robotcontroller.external.samples.SensorGoBildaPinpoint;
import org.firstinspires.ftc.robotcore.internal.camera.delegating.DelegatingCaptureSequence;

@TeleOp

public class DriveTrain extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    public DcMotor frontLeftDrive = null;
    public DcMotor backLeftDrive = null;
    public DcMotor frontRightDrive = null;
    public DcMotor backRightDrive = null;
    public DcMotorEx turretMotor = null;
    public DcMotor intakeMotor = null;
    public DcMotor intakeMotorBack = null;
    public DcMotorEx shooterMotor = null;
    public Servo hoodServo = null;
    public I2cDevice pinpoint = null;

    @Override
    public void runOpMode() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret_motor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor_front");
        intakeMotorBack = hardwareMap.get(DcMotor.class, "intake_motor_back");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        hoodServo = hardwareMap.get(Servo.class, "hood_servo");

        //To be changed

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotorBack.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);

        //turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //To be changed


        telemetry.addData("Status", "Initialized");
        telemetry.addData("hoodServo", hoodServo.getPosition());
        telemetry.update();


        ElapsedTime shooterTimer = new ElapsedTime();

        ADRC turretAdrc = new ADRC(2510.4, 1.0, 70.0);
        TurretAutoAim turretAutoAim = new TurretAutoAim();

        waitForStart();
        runtime.reset();
        double lastTurretTime = System.nanoTime() / 1e9;

        while (opModeIsActive()) {
            double currentTurretTime = System.nanoTime() / 1e9;
            double turretDt = currentTurretTime - lastTurretTime;
            lastTurretTime = currentTurretTime;

            double turretTargetAngle = 0;

//            double turretTargetAngle = turretAutoAim.robotRotate(currentPose);

            double currentTurretAngle = turretMotor.getCurrentPosition() * (360.0 / 1478.675);

            double turretEffort = turretAdrc.process(turretTargetAngle, currentTurretAngle, turretDt);

            turretMotor.setPower(turretEffort);
            double modifier = 1;

            if (gamepad1.left_bumper) {
                modifier = 0.5;
            }
            if (gamepad1.right_bumper) {
                modifier = 1.5;
            }

            if (gamepad2.a) {
                shooterMotor.setPower(0.7);
                if (gamepad2.right_bumper) {
                    intakeMotor.setPower(-1);
                    intakeMotorBack.setPower(-1);
                } else {
                    intakeMotor.setPower(1);
                    intakeMotorBack.setPower(1);
                }
            } else {
                shooterMotor.setPower(0);
                intakeMotorBack.setPower(0);
                intakeMotor.setPower(0);
            }

            if (gamepad2.b) {
                if (gamepad2.right_bumper) {
                    hoodServo.setPosition(0.3);
                } else {
                    hoodServo.setPosition(0.15);
                }
            } else {
                hoodServo.setPosition(0);
            }

            double max;

            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double frontLeftPower = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower = axial - lateral + yaw;
            double backRightPower = axial + lateral - yaw;

            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

            //frontLeftDrive.setPower(frontLeftPower * modifier);
            //frontRightDrive.setPower(frontRightPower * modifier);
            //backLeftDrive.setPower(backLeftPower * modifier);
            backRightDrive.setPower(backRightPower * modifier);

            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("dt", turretDt);
            telemetry.update();
        }
    }
}