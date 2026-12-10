package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "FlowerPathRed", group = "Autonomous")
public class FlowerPathRed extends LinearOpMode {

    private Follower follower;
    private DcMotorEx shooterMotor;
    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    private boolean spunUp = false;
    private boolean readyToShoot = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 10, 90);
    private final Pose path1 = poseFactory.of(59, 10, 270);
    private final Pose point2Start = poseFactory.of(59, 10, 270);
    private final Pose point2 = poseFactory.of(21.5156, 46.9122, 180);
    private final Pose point2Control1 = poseFactory.of(31.0572, 21.7219, 0);
    private final Pose point3 = poseFactory.of(9.0129, 47.1225, 179.0363);
    private final Pose point4Start = poseFactory.of(9.0129, 47.1225, 180);
    private final Pose point4 = poseFactory.of(25.0451, 46.7517, 180);
    private final Pose point5 = poseFactory.of(8.5821, 46.8822, 179.5458);
    private final Pose point6Start = poseFactory.of(8.5821, 46.8822, 180);
    private final Pose point6 = poseFactory.of(26.8717, 47.283, 180);
    private final Pose point7Start = poseFactory.of(26.8717, 47.283, 180);
    private final Pose point7 = poseFactory.of(60.4408, 133.1816, 90);
    private final Pose point7Control1 = poseFactory.of(7.7629, 106.7076, 0);
    private final Pose point7Control2 = poseFactory.of(56.5557, 105.6771, 0);
    private final Pose point8Start = poseFactory.of(60.4408, 133.1816, 90);
    private final Pose point8 = poseFactory.of(14.0003, 118.5423, 0);
    private final Pose point8Control1 = poseFactory.of(85.7779, 112.1081, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                shootFor(3000),
                follow(follower, path2()),
                follow(follower, path3()),
                waitMs(2000),
                follow(follower, path4()),
                follow(follower, path5()),
                waitMs(2000),
                follow(follower, path6()),
                follow(follower, path7()),
                shootFor(5000),
                follow(follower, path8())
        );
    }

    // Runs the shooter for the given time, then stops it
    private Command shootFor(int ms) {
        return sequential(
                instant(() -> {
                    spunUp = false;
                    readyToShoot = false;
                }),
                race(
                        waitMs(ms),
                        infinite(() -> runShooter())
                ),
                instant(() -> stopShooter())
        );
    }

    // Same logic as TellyOp: spin up, drop to shooting speed, then run transfer and intake
    private void runShooter() {
        double measuredRpm = shooterMotor.getVelocity() * 60.0 / TellyOp.SHOOTER_TICKS_PER_REV;

        if (!spunUp) {
            spunUp = measuredRpm >= TellyOp.SHOOTER_SPINUP_RPM - TellyOp.SHOOTER_RPM_TOLERANCE;
        } else if (!readyToShoot) {
            readyToShoot = measuredRpm <= TellyOp.SHOOTER_RPM + TellyOp.SHOOTER_RPM_TOLERANCE;
        }

        double targetRpm = spunUp ? TellyOp.SHOOTER_RPM : TellyOp.SHOOTER_SPINUP_RPM;
        shooterMotor.setVelocity(
                TellyOp.rpmToTicksPerSec(targetRpm, TellyOp.SHOOTER_TICKS_PER_REV));
        // Transfer and intake stay off until the shooter is ready
        transferMotor.setPower(readyToShoot ? TellyOp.TRANSFER_POWER : 0);
        double intakeRpm = readyToShoot ? TellyOp.INTAKE_RPM : 0;
        intakeMotor.setVelocity(
                TellyOp.rpmToTicksPerSec(intakeRpm, TellyOp.INTAKE_TICKS_PER_REV));
    }

    private void stopShooter() {
        shooterMotor.setVelocity(0);
        transferMotor.setPower(0);
        intakeMotor.setVelocity(0);
    }

    private void initShooter() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        boolean pidfTuned = TellyOp.SHOOTER_PIDF.p != 0 || TellyOp.SHOOTER_PIDF.i != 0
                || TellyOp.SHOOTER_PIDF.d != 0 || TellyOp.SHOOTER_PIDF.f != 0;
        if (pidfTuned) {
            shooterMotor.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, TellyOp.SHOOTER_PIDF);
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        initShooter();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Shooter RPM",
                    shooterMotor.getVelocity() * 60.0 / TellyOp.SHOOTER_TICKS_PER_REV);
            telemetry.addData("Ready to shoot", readyToShoot);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7Control2, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }
}