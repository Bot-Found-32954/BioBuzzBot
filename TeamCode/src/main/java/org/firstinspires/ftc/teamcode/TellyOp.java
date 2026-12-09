package org.firstinspires.ftc.teamcode;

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

@TeleOp(name = "TellyOp", group = "Teleop")
public class TellyOp extends OpMode {

    // Shooter (flywheel)
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double SHOOTER_RPM = 2000;
    static final double SHOOTER_REVERSE_RPM = 700;
    static final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(0.0, 0.0, 0.0, 0.0);

    // Intake and transfer
    static final double INTAKE_TICKS_PER_REV = 300;
    static final double INTAKE_RPM = 1100;
    static final double TRANSFER_POWER = 1.0;

    private Follower follower;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // All zeros = not tuned yet, so keep the motor's default velocity PIDF instead.
        boolean pidfTuned = SHOOTER_PIDF.p != 0 || SHOOTER_PIDF.i != 0
                || SHOOTER_PIDF.d != 0 || SHOOTER_PIDF.f != 0;
        if (pidfTuned) {
            shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void loop() {
        // ---------- Drive (gamepad 1) ----------
        // Face the robot away from you and press OPTIONS to re-zero field-centric heading.
        if (gamepad1.options) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), 0));
        }

        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()));
        follower.update();

        // ---------- Mechanisms (gamepad 2) ----------
        boolean intaking = gamepad2.right_trigger_pressed;


        // Intake: left trigger in, left bumper out
        double intakeRpm = 0;
        if (intaking) intakeRpm = INTAKE_RPM;
        else if (gamepad2.right_bumper) intakeRpm = -INTAKE_RPM;
        intakeMotor.setVelocity(rpmToTicksPerSec(intakeRpm, INTAKE_TICKS_PER_REV));

        // Transfer: runs with intake, or B forward / X reverse
        double transferPower = 0;
        if (intaking || gamepad2.b) transferPower = TRANSFER_POWER;
        else if (gamepad2.x) transferPower = -TRANSFER_POWER;
        transferMotor.setPower(transferPower);

        // Shooter: right trigger shoots, right bumper (or intaking) reverses
        double shooterRpm = 0;
        if (gamepad2.left_trigger_pressed) shooterRpm = SHOOTER_RPM;
        else if (gamepad2.left_bumper || intaking) shooterRpm = -SHOOTER_REVERSE_RPM;
        shooterMotor.setVelocity(rpmToTicksPerSec(shooterRpm, SHOOTER_TICKS_PER_REV));

        telemetry.addData("Shooter RPM", "%.0f / %.0f",
                shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV, shooterRpm);
        telemetry.update();
    }
}
