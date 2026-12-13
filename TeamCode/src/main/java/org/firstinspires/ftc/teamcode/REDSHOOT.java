
package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "AutoPathShoot", group = "Autonomous")
public class REDSHOOT extends LinearOpMode {

    // =================================
    // SHOOTER SETTINGS
    // =================================

    public static double SHOOTER_RPM = 3700;
    public static double SHOOTER_TICKS_PER_REV = 28.0;

    public static double SHOOTER_P = 15.450;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 11.82;

    public static boolean USE_BANG_BANG = true;

    public static double BANG_BANG_ENTER_RPM = 300;
    public static double BANG_BANG_EXIT_RPM = 100;
    public static double BANG_BANG_POWER = 1.0;

    public static double TRANSFER_POWER = 1.0;

    // =================================
    // SHOOTING TIMING (MILLISECONDS)
    // =================================

    public static double INITIAL_SPINUP_MS = 3000;
    public static double TRANSFER_TIME_MS = 2000;
    public static double RECOVERY_TIME_MS = 1000;

    // =================================
    // HARDWARE
    // =================================

    private Follower follower;

    private DcMotorEx shooterMotor;
    private DcMotor transferMotor;

    private boolean shooterFullPower = false;
    private boolean shooting = false;

    private boolean routineFinished = false;

    // =================================
    // PEDRO POSITIONS
    // =================================

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start =
            poseFactory.of(59, 10, 90);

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

    // =================================
    // SHOOTER RPM
    // =================================

    private double rpmToTicks(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private double getShooterRPM() {
        return shooterMotor.getVelocity()
                * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    // =================================
    // SHOOTER PIDF
    // =================================

    private void setShooterPIDF() {
        shooterMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        SHOOTER_P,
                        SHOOTER_I,
                        SHOOTER_D,
                        SHOOTER_F
                )
        );
    }

    private void updateShooter() {

        double measuredRPM = getShooterRPM();

        boolean wantFullPower = false;

        if (shooting && USE_BANG_BANG) {

            if (shooterFullPower) {
                wantFullPower =
                        measuredRPM <
                                SHOOTER_RPM - BANG_BANG_EXIT_RPM;
            } else {
                wantFullPower =
                        measuredRPM <
                                SHOOTER_RPM - BANG_BANG_ENTER_RPM;
            }
        }

        if (wantFullPower && !shooterFullPower) {
            shooterMotor.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER
            );
        }

        if (!wantFullPower && shooterFullPower) {
            shooterMotor.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );
        }

        shooterFullPower = wantFullPower;

        if (!shooting) {
            shooterMotor.setVelocity(0);
            shooterMotor.setPower(0);
        } else if (shooterFullPower) {
            shooterMotor.setPower(BANG_BANG_POWER);
        } else {
            shooterMotor.setVelocity(
                    rpmToTicks(SHOOTER_RPM)
            );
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

        shooting = false;

        shooterMotor.setVelocity(0);
        shooterMotor.setPower(0);
    }

    // =================================
    // ORIGINAL PEDRO CURVE
    // =================================

    public Path path1() {

        return Paths.curve(
                start,
                point1Control1,
                point1Control2,
                point1
        ).heading(
                com.pedropathing.paths.interpolator.Interpolator
                        .piecewise()
                        .until(
                                1,
                                com.pedropathing.paths.interpolator.Interpolator
                                        .linear(
                                                point1Segment1Start,
                                                point1Segment1End
                                        )
                        )
        );
    }

    // =================================
    // SHOOTING COMMAND
    // =================================

    private Command shoot() {

        return sequential(

                // Start shooter
                instant(() -> {
                    shooting = true;
                    transferMotor.setPower(0);
                }),

                // Initial spin-up
                waitMs(INITIAL_SPINUP_MS),

                // Shot 1
                instant(() ->
                        transferMotor.setPower(TRANSFER_POWER)
                ),
                waitMs(TRANSFER_TIME_MS),
                instant(() ->
                        transferMotor.setPower(0)
                ),

                // RPM recovery
                waitMs(RECOVERY_TIME_MS),

                // Shot 2
                instant(() ->
                        transferMotor.setPower(TRANSFER_POWER)
                ),
                waitMs(TRANSFER_TIME_MS),
                instant(() ->
                        transferMotor.setPower(0)
                ),

                // RPM recovery
                waitMs(RECOVERY_TIME_MS),

                // Shot 3
                instant(() ->
                        transferMotor.setPower(TRANSFER_POWER)
                ),
                waitMs(TRANSFER_TIME_MS),
                instant(() ->
                        transferMotor.setPower(0)
                ),

                // RPM recovery
                waitMs(RECOVERY_TIME_MS),

                // Shot 4
                instant(() ->
                        transferMotor.setPower(TRANSFER_POWER)
                ),
                waitMs(TRANSFER_TIME_MS),

                // Stop everything before movement
                instant(() -> {
                    transferMotor.setPower(0);
                    stopShooter();
                })
        );
    }

    // =================================
    // COMPLETE AUTO ROUTINE
    // =================================

    public Command autoRoutine() {

        return sequential(
                shoot(),

                follow(follower, path1()),

                instant(() -> {
                    routineFinished = true;
                })
        );
    }

    // =================================
    // MAIN
    // =================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        // HARDWARE

        shooterMotor = hardwareMap.get(
                DcMotorEx.class,
                "shooterMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotor.class,
                "transferMotor"
        );

        shooterMotor.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        shooterMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        setShooterPIDF();

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        transferMotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        // PEDRO

        follower = Constants.create(hardwareMap);

        follower.setPose(start);
        follower.update();

        telemetry.addLine("AUTO READY");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopShooter();
            return;
        }

        // SCHEDULE AUTO

        schedule(autoRoutine());

        // MAIN LOOP

        while (opModeIsActive() && !routineFinished) {

            follower.update();

            Scheduler.execute();

            updateShooter();

            telemetry.addData(
                    "Shooter RPM",
                    "%.0f",
                    getShooterRPM()
            );

            telemetry.addData(
                    "Target RPM",
                    SHOOTER_RPM
            );

            telemetry.addData(
                    "Shooter Mode",
                    shooterFullPower ? "BANG BANG" : "PID"
            );

            telemetry.addData(
                    "Transfer Power",
                    transferMotor.getPower()
            );

            telemetry.addData(
                    "X",
                    follower.pose().x()
            );

            telemetry.addData(
                    "Y",
                    follower.pose().y()
            );

            telemetry.addData(
                    "Heading",
                    follower.pose().heading()
            );

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );
            }

            telemetry.update();
        }

        // FINAL SAFETY STOP

        stopShooter();

        telemetry.addLine("AUTONOMOUS COMPLETE");
        telemetry.update();
    }
}
