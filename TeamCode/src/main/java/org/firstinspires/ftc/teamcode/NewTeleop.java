package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "NewTeleop", group = "Teleop")
public class NewTeleop extends OpMode {

    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double INTAKE_TICKS_PER_REV  = 300;
    static final double SHOOTER_MAX_RPM       = 5500;
    static final double INTAKE_MAX_RPM        = 1100;

    static final double TRANSFER_SPEED_MULTIPLIER = 1.0;
    static final double SHOOTER_REVERSE_MAX_RPM = 700;
    static final double SHOOTER_P = 0.0;
    static final double SHOOTER_I = 0.0;
    static final double SHOOTER_D = 0.0;
    static final double SHOOTER_F = 0.0;

    private Follower follower;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;
    private double intakeMaxTicksPerSec;

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    @Override
    public void init() {
        // Drivetrain motors, directions, and localization are all configured in
        // your Pedro Constants class (motor names, reverse flags, localizer).
        follower = Constants.create(hardwareMap);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.dcMotor.get("transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));

        intakeMaxTicksPerSec = rpmToTicksPerSec(INTAKE_MAX_RPM, INTAKE_TICKS_PER_REV);
    }

    @Override
    public void start() {
        // To start from where Auto ended, replace this with OpModeStorage.autonomousEndPose
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void loop() {


        if (gamepad1.options) {
            Pose current = follower.pose();
            follower.setPose(new Pose(current.x(), current.y(), 0));
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        if (gamepad2.left_trigger_pressed) {
            intakeMotor.setVelocity(intakeMaxTicksPerSec);
            transferMotor.setPower(1.0);
            shooterMotor.setVelocity(-rpmToTicksPerSec(SHOOTER_REVERSE_MAX_RPM, SHOOTER_TICKS_PER_REV));
        } else if (gamepad2.left_bumper) {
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

        Pose robotPose = follower.pose();
        telemetry.addData("Drive mode", "FIELD-centric (Pedro)");
        telemetry.addData("Robot X (in)", robotPose.x());
        telemetry.addData("Robot Y (in)", robotPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Shooter RPM", shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV);
        telemetry.addData("Intake RPM", intakeMotor.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV);
        telemetry.update();
    }
}