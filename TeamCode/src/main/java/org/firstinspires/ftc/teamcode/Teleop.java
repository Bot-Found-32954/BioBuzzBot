package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "MainTeleop", group = "Teleop")
public class Teleop extends LinearOpMode {

    static final double DRIVE_TICKS_PER_REV   = 537.7;
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double INTAKE_TICKS_PER_REV  = 300;
    static final double DRIVE_MAX_RPM           = 190;
    static final double SHOOTER_MAX_RPM         = 5500;
    static final double INTAKE_MAX_RPM          = 1100;

    static final double TRANSFER_SPEED_MULTIPLIER = 1.0;
    static final double SHOOTER_REVERSE_MAX_RPM = 700;

    // Shooter velocity PIDF: tune these with the ShooterPIDFTuner opmode,
    // then paste the values it shows on telemetry here.
    static final double SHOOTER_P = 10.0;
    static final double SHOOTER_I = 0.0;
    static final double SHOOTER_D = 0.0;
    static final double SHOOTER_F = 11.7;

    // Hardware-map names for each physical wheel.
    // If the wheel test (hold gamepad1 left bumper) shows a button spinning the
    // wrong wheel, swap the matching names here.
    static final String FL_NAME = "frontLeftMotor";
    static final String BL_NAME = "backLeftMotor";
    static final String FR_NAME = "backRightMotor";   // was crossed in the original code
    static final String BR_NAME = "frontRightMotor";  // was crossed in the original code

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx frontLeftMotor = hardwareMap.get(DcMotorEx.class, FL_NAME);
        DcMotorEx backLeftMotor = hardwareMap.get(DcMotorEx.class, BL_NAME);
        DcMotorEx frontRightMotor = hardwareMap.get(DcMotorEx.class, FR_NAME);
        DcMotorEx backRightMotor = hardwareMap.get(DcMotorEx.class, BR_NAME);

        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        DcMotor transferMotor = hardwareMap.dcMotor.get("transferMotor");
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));

        IMU imu = hardwareMap.get(IMU.class, "imu");

        // MUST match how the Control Hub is physically mounted.
        // Logo = the REV logo printed on the hub. USB = the direction the USB ports point.
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
        imu.resetYaw();

        waitForStart();

        if (isStopRequested()) return;

        double driveMaxTicksPerSec = rpmToTicksPerSec(DRIVE_MAX_RPM, DRIVE_TICKS_PER_REV);
        double intakeMaxTicksPerSec = rpmToTicksPerSec(INTAKE_MAX_RPM, INTAKE_TICKS_PER_REV);

        boolean fieldCentric = true;
        boolean lastRightBumper = false;

        while (opModeIsActive()) {

            // ===================== DRIVETRAIN (GAMEPAD 1) =====================
            // Right bumper toggles field-centric / robot-centric (handy for debugging)
            boolean rb = gamepad1.right_bumper;
            if (rb && !lastRightBumper) fieldCentric = !fieldCentric;
            lastRightBumper = rb;

            double y = -gamepad1.left_stick_y;  // stick Y is reversed
            double x = gamepad1.left_stick_x;   // NOT negated (standard mecanum)
            double rx = gamepad1.right_stick_x;

            // Face the robot away from you, then press OPTIONS to zero the heading
            if (gamepad1.options) {
                imu.resetYaw();
            }

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double heading = fieldCentric ? botHeading : 0.0;

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            if (gamepad1.left_bumper) {
                // WHEEL TEST: hold left bumper, then hold one of Y / B / A / X.
                // Y = front left, B = front right, A = back right, X = back left.
                // The matching physical wheel should spin FORWARD (robot on blocks!).
                double t = 0.4;
                frontLeftMotor.setPower(gamepad1.y ? t : 0);
                frontRightMotor.setPower(gamepad1.b ? t : 0);
                backRightMotor.setPower(gamepad1.a ? t : 0);
                backLeftMotor.setPower(gamepad1.x ? t : 0);
            } else {
                frontLeftMotor.setVelocity(frontLeftPower * driveMaxTicksPerSec);
                backLeftMotor.setVelocity(backLeftPower * driveMaxTicksPerSec);
                frontRightMotor.setVelocity(frontRightPower * driveMaxTicksPerSec);
                backRightMotor.setVelocity(backRightPower * driveMaxTicksPerSec);
            }

            // ===================== SHOOTER CONTROLLER (GAMEPAD 2) =====================
            if (gamepad2.left_trigger_pressed) {
                intakeMotor.setVelocity(intakeMaxTicksPerSec);
                transferMotor.setPower(1.0);
                shooterMotor.setVelocity(-rpmToTicksPerSec(SHOOTER_REVERSE_MAX_RPM, SHOOTER_TICKS_PER_REV));
            } else if (gamepad2.left_bumper){
                intakeMotor.setVelocity(-intakeMaxTicksPerSec);
            } else {
                intakeMotor.setVelocity(0);
            }
            if (gamepad2.b) {
                transferMotor.setPower(TRANSFER_SPEED_MULTIPLIER);
            } else if (gamepad2.x) {
                transferMotor.setPower(-TRANSFER_SPEED_MULTIPLIER);
            } else {
                transferMotor.setPower(0);
            }

            if (gamepad2.right_trigger_pressed) {
                shooterMotor.setVelocity(rpmToTicksPerSec(SHOOTER_MAX_RPM, SHOOTER_TICKS_PER_REV));
            } else if (gamepad2.right_bumper) {
                shooterMotor.setVelocity(-rpmToTicksPerSec(SHOOTER_REVERSE_MAX_RPM, SHOOTER_TICKS_PER_REV));
            } else {
                shooterMotor.setVelocity(0);
            }

            telemetry.addData("Drive mode", fieldCentric ? "FIELD-centric" : "ROBOT-centric");
            telemetry.addData("Yaw (deg, + = turning left)", Math.toDegrees(botHeading));
            telemetry.addData("Shooter RPM", shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV);
            telemetry.addData("Intake RPM", intakeMotor.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV);
            telemetry.addData("FL RPM", frontLeftMotor.getVelocity() * 60.0 / DRIVE_TICKS_PER_REV);
            telemetry.addData("BL RPM", backLeftMotor.getVelocity() * 60.0 / DRIVE_TICKS_PER_REV);
            telemetry.addData("FR RPM", frontRightMotor.getVelocity() * 60.0 / DRIVE_TICKS_PER_REV);
            telemetry.addData("BR RPM", backRightMotor.getVelocity() * 60.0 / DRIVE_TICKS_PER_REV);
            telemetry.update();
        }
    }
}
