
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(name = "AutoPathShoot", group = "Autonomous")
public class AutoPathShoot extends LinearOpMode {

    // SHOOTER SETTINGS

    public static double SHOOTER_RPM = 3700;
    public static double SHOOTER_TICKS_PER_REV = 28.0;

    public static double SHOOTER_P = 25.0;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 12.5;

    public static boolean USE_BANG_BANG = true;
    public static double BANG_BANG_ENTER_RPM = 300;
    public static double BANG_BANG_EXIT_RPM = 100;
    public static double BANG_BANG_POWER = 1.0;

    public static double TRANSFER_POWER = 1.0;

    public static double INITIAL_SPINUP = 5.0;
    public static double TRANSFER_TIME = 1.0;
    public static double RECOVERY_TIME = 3.0;

    private Follower follower;

    private DcMotorEx shooterMotor;
    private DcMotor transferMotor;

    private boolean shooterFullPower = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // PATH POSITIONS

    private final Pose start = poseFactory.of(59, 10, 90);

    private final Pose point1 =
            poseFactory.of(10.6131, 102.6218, 90);

    private final Pose point1Control1 =
            poseFactory.of(15, 25, 0);

    private final Pose point1Control2 =
            poseFactory.of(44.4018, 102.4973, 0);

    private final Pose point1Segment1Start =
            poseFactory.of(10.6131, 102.6218, 270);

    private final Pose point1Segment1End =
            poseFactory.of(10.6131, 102.6218, 90);

    // RPM CONVERSION

    private double rpmToTicks(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private double getShooterRPM() {
        return shooterMotor.getVelocity()
                * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    // SHOOTER PIDF

    private void shooterPIDFLoop(double targetRPM) {

        shooterMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        SHOOTER_P,
                        SHOOTER_I,
                        SHOOTER_D,
                        SHOOTER_F
                )
        );

        shooterMotor.setVelocity(rpmToTicks(targetRPM));
    }

    // BANG BANG + PID

    private void updateShooter(double targetRPM, double measuredRPM) {

        boolean wantFullPower = false;

        if (USE_BANG_BANG && targetRPM > 0) {

            if (shooterFullPower) {
                wantFullPower =
                        measuredRPM < targetRPM - BANG_BANG_EXIT_RPM;
            } else {
                wantFullPower =
                        measuredRPM < targetRPM - BANG_BANG_ENTER_RPM;
            }
        }

        if (wantFullPower && !shooterFullPower) {
            shooterMotor.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER
            );
        } else if (!wantFullPower && shooterFullPower) {
            shooterMotor.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );
        }

        shooterFullPower = wantFullPower;

        if (shooterFullPower) {
            shooterMotor.setPower(BANG_BANG_POWER);
        } else {
            shooterPIDFLoop(targetRPM);
        }
    }

    private void stopShooter() {

        transferMotor.setPower(0);

        if (shooterFullPower) {
            shooterMotor.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );
            shooterFullPower = false;
        }

        shooterMotor.setVelocity(0);
        shooterMotor.setPower(0);
    }

    // ORIGINAL PEDRO PATH

    public Path path1() {

        return Paths.curve(
                start,
                point1Control1,
                point1Control2,
                point1
        ).heading(
                Interpolator.piecewise().until(
                        1,
                        Interpolator.linear(
                                point1Segment1Start,
                                point1Segment1End
                        )
                )
        );
    }

    // TIMED SHOOTING STAGE

    private void runStage(double duration, boolean transferOn) {

        transferMotor.setPower(
                transferOn ? -TRANSFER_POWER : 0
        );

        com.qualcomm.robotcore.util.ElapsedTime timer =
                new com.qualcomm.robotcore.util.ElapsedTime();

        timer.reset();

        while (opModeIsActive() && timer.seconds() < duration) {

            double rpm = getShooterRPM();

            updateShooter(SHOOTER_RPM, rpm);

            telemetry.addData("Shooter RPM", "%.0f", rpm);
            telemetry.addData("Target RPM", SHOOTER_RPM);
            telemetry.addData(
                    "Shooter Mode",
                    shooterFullPower ? "FULL POWER" : "PID"
            );
            telemetry.addData(
                    "Transfer",
                    transferOn ? "ON" : "OFF"
            );
            telemetry.addData("Stage Time", timer.seconds());
            telemetry.update();
        }

        transferMotor.setPower(0);
    }

    @Override
    public void runOpMode() {

        // HARDWARE INITIALIZATION

        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(
                DcMotorEx.class, "shooterMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotor.class, "transferMotor"
        );

        shooterMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        transferMotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        follower.setPose(start);
        follower.update();

        telemetry.addLine("Auto Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // =================================
        // SHOOTING SEQUENCE
        // =================================

        // Initial spin-up: 5 seconds
        runStage(INITIAL_SPINUP, false);

        // SHOT 1
        runStage(TRANSFER_TIME, true);

        // RPM recovery
        runStage(RECOVERY_TIME, false);

        // SHOT 2
        runStage(TRANSFER_TIME, true);

        // RPM recovery
        runStage(RECOVERY_TIME, false);

        // SHOT 3
        runStage(TRANSFER_TIME, true);

        // RPM recovery
        runStage(RECOVERY_TIME, false);

        // SHOT 4
        runStage(TRANSFER_TIME, true);

        // =================================
        // STOP SHOOTER
        // =================================

        stopShooter();

        if (!opModeIsActive()) return;

        // =================================
        // PEDRO PATH MOVEMENT
        // =================================

        telemetry.addLine("SHOOTING COMPLETE");
        telemetry.addLine("FOLLOWING PATH 1");
        telemetry.update();

        follower.followPath(path1());

        while (opModeIsActive() && follower.isBusy()) {

            follower.update();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData(
                    "Heading",
                    follower.pose().heading()
            );

            telemetry.addData(
                    "Distance Remaining",
                    follower.distanceToEndpoint()
            );

            telemetry.update();
        }

        // FINISH

        stopShooter();

        telemetry.addLine("AUTONOMOUS COMPLETE");
        telemetry.update();
    }

    @Override
    public void stop() {

        if (shooterMotor != null) {
            shooterMotor.setPower(0);
        }

        if (transferMotor != null) {
            transferMotor.setPower(0);
        }
    }
}
