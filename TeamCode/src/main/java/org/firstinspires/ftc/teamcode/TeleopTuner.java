package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Shooter velocity PIDF tuner. Shooter controls are the same as Teleop (gamepad 2;
 * gamepad 1 also works for everything so it can't get missed).
 *
 *  Same as Teleop:
 *   Right trigger (hold)  : spin shooter to the target RPM
 *   Right bumper (hold)   : reverse shooter at SHOOTER_REVERSE_MAX_RPM
 *
 *  Tuning (these buttons are unused by the shooter in Teleop):
 *   D-pad up / down       : P +1 / -1
 *   D-pad right / left    : F +0.1 / -0.1
 *   Y / A                 : I +0.1 / -0.1
 *   B / X                 : D +0.1 / -0.1
 *   Right / left stick click : target RPM +100 / -100
 *   Left trigger (hold)   : full power, no load -> measures max ticks/sec, suggests F
 *
 * When you're happy, copy the "Paste into Teleop" line into SHOOTER_P/I/D/F in Teleop.java.
 */
@TeleOp(name = "ShooterPIDFTuner", group = "Tuning")
public class TeleopTuner extends LinearOpMode {

    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double SHOOTER_REVERSE_MAX_RPM = 700;

    static double rpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    static double ticksPerSecToRpm(double tps) {
        return tps * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        // Same shooter setup as Teleop
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Starting values (same as Teleop)
        double p = 10.0;
        double i = 0.0;
        double d = 0.0;
        double f = 11.7;
        double targetRpm = 4500;

        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f));

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastY = false, lastA = false, lastB = false, lastX = false;
        boolean lastRsb = false, lastLsb = false;

        double maxObservedTicksPerSec = 0;

        telemetry.addLine("Ready. Press START. Hold right trigger (gamepad 2) to spin up.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Either controller works
            boolean up = gamepad2.dpad_up || gamepad1.dpad_up;
            boolean down = gamepad2.dpad_down || gamepad1.dpad_down;
            boolean left = gamepad2.dpad_left || gamepad1.dpad_left;
            boolean right = gamepad2.dpad_right || gamepad1.dpad_right;
            boolean y = gamepad2.y || gamepad1.y;
            boolean a = gamepad2.a || gamepad1.a;
            boolean b = gamepad2.b || gamepad1.b;
            boolean x = gamepad2.x || gamepad1.x;
            boolean rsb = gamepad2.right_stick_button || gamepad1.right_stick_button;
            boolean lsb = gamepad2.left_stick_button || gamepad1.left_stick_button;
            boolean lt = gamepad2.left_trigger_pressed || gamepad1.left_trigger_pressed;
            boolean rt = gamepad2.right_trigger_pressed || gamepad1.right_trigger_pressed;
            boolean rb = gamepad2.right_bumper || gamepad1.right_bumper;

            boolean changed = false;
            if (up && !lastUp)       { p += 1.0; changed = true; }
            if (down && !lastDown)   { p = Math.max(0, p - 1.0); changed = true; }
            if (right && !lastRight) { f += 0.1; changed = true; }
            if (left && !lastLeft)   { f = Math.max(0, f - 0.1); changed = true; }
            if (y && !lastY)         { i += 0.1; changed = true; }
            if (a && !lastA)         { i = Math.max(0, i - 0.1); changed = true; }
            if (b && !lastB)         { d += 0.1; changed = true; }
            if (x && !lastX)         { d = Math.max(0, d - 0.1); changed = true; }
            if (rsb && !lastRsb)     { targetRpm += 100; }
            if (lsb && !lastLsb)     { targetRpm = Math.max(0, targetRpm - 100); }

            lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
            lastY = y; lastA = a; lastB = b; lastX = x;
            lastRsb = rsb; lastLsb = lsb;

            if (changed) {
                shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(p, i, d, f));
            }

            String mode;
            if (lt) {
                // Full power, no load: record the motor's max speed
                shooterMotor.setPower(1.0);
                maxObservedTicksPerSec = Math.max(maxObservedTicksPerSec, shooterMotor.getVelocity());
                mode = "MEASURING MAX (full power)";
            } else if (rt) {
                shooterMotor.setVelocity(rpmToTicksPerSec(targetRpm));
                mode = "SPINNING to target";
            } else if (rb) {
                shooterMotor.setVelocity(-rpmToTicksPerSec(SHOOTER_REVERSE_MAX_RPM));
                mode = "REVERSE";
            } else {
                shooterMotor.setVelocity(0);
                mode = "stopped";
            }

            double actualRpm = ticksPerSecToRpm(shooterMotor.getVelocity());

            telemetry.addData("Mode", mode);
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Actual RPM", actualRpm);
            telemetry.addData("Error RPM", rt ? targetRpm - actualRpm : 0);
            telemetry.addLine();
            telemetry.addData("P", "%.2f", p);
            telemetry.addData("I", "%.2f", i);
            telemetry.addData("D", "%.2f", d);
            telemetry.addData("F", "%.3f", f);
            telemetry.addLine();
            telemetry.addData("Max observed ticks/sec", maxObservedTicksPerSec);
            telemetry.addData("Max observed RPM", ticksPerSecToRpm(maxObservedTicksPerSec));
            telemetry.addData("Suggested F",
                    maxObservedTicksPerSec > 0 ? 32767.0 / maxObservedTicksPerSec : 0);
            telemetry.addLine();
            telemetry.addData("Paste into Teleop",
                    "SHOOTER_P=%.2f, SHOOTER_I=%.2f, SHOOTER_D=%.2f, SHOOTER_F=%.3f", p, i, d, f);
            telemetry.addData("Raw inputs (gp1/gp2 RT)", "%.2f / %.2f",
                    gamepad1.right_trigger, gamepad2.right_trigger);
            telemetry.update();
        }

        shooterMotor.setVelocity(0);
    }
}