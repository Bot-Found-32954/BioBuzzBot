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
    static final boolean SHOOTER_BYPASS_TEST = false;

    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double INTAKE_TICKS_PER_REV  = 300;
    static final double SHOOTER_MAX_RPM       = 4500;
    static final double INTAKE_MAX_RPM        = 1100;

    static final double TRANSFER_SPEED_MULTIPLIER = 1.0;
    static final double SHOOTER_REVERSE_MAX_RPM   = 700;


    static final double SHOOTER_P = 2.0;
    static final double SHOOTER_I = 0.0;
    static final double SHOOTER_D = 0.0;
    static final double SHOOTER_F = 11.7;

    private Follower follower;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;
    private double intakeMaxTicksPerSec;

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    /** Commands the shooter in whichever mode is active. Input is -1..1 of max speed. */
    private void commandShooter(double fraction, double maxRpm) {
        if (SHOOTER_BYPASS_TEST) {
            shooterMotor.setPower(fraction);
        } else {
            shooterMotor.setVelocity(fraction * rpmToTicksPerSec(maxRpm, SHOOTER_TICKS_PER_REV));
        }
    }

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.dcMotor.get("transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (SHOOTER_BYPASS_TEST) {
            shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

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


        boolean intaking = gamepad2.left_trigger_pressed;

        // Intake
        if (intaking) {
            intakeMotor.setVelocity(intakeMaxTicksPerSec);
        } else if (gamepad2.left_bumper) {
            intakeMotor.setVelocity(-intakeMaxTicksPerSec);
        } else {
            intakeMotor.setVelocity(0);
        }

        if (intaking || gamepad2.b) {
            transferMotor.setPower(TRANSFER_SPEED_MULTIPLIER);
        } else if (gamepad2.x) {
            transferMotor.setPower(-TRANSFER_SPEED_MULTIPLIER);
        } else {
            transferMotor.setPower(0);
        }

        if (gamepad2.right_trigger_pressed) {
            commandShooter(1.0, SHOOTER_MAX_RPM);
        } else if (gamepad2.right_bumper || intaking) {
            commandShooter(-1.0, SHOOTER_REVERSE_MAX_RPM);
        } else {
            commandShooter(0.0, SHOOTER_MAX_RPM);
        }

        Pose robotPose = follower.pose();
        telemetry.addData("Drive mode", "FIELD-centric (Pedro)");
        telemetry.addData("Robot X (in)", robotPose.x());
        telemetry.addData("Robot Y (in)", robotPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Shooter mode", SHOOTER_BYPASS_TEST ? "BYPASS (raw power)" : "Velocity PIDF");
        telemetry.addData("Shooter power", shooterMotor.getPower());
        telemetry.addData("Shooter ticks/s", shooterMotor.getVelocity());
        telemetry.addData("Shooter RPM", shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV);
        telemetry.addData("Shooter encoder", shooterMotor.getCurrentPosition());
        telemetry.addData("Intake RPM", intakeMotor.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV);
        telemetry.update();
    }
}