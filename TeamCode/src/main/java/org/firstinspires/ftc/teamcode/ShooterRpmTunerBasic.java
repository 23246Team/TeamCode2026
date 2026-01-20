package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


@TeleOp(name = "Shooter RPM Tuner (Basic)", group = "Tuning")
public class ShooterRpmTunerBasic extends LinearOpMode {

    private DcMotorEx rightOuttake;
    private DcMotorEx leftOuttake;

    // CHANGE THIS if your motor encoder CPR is different
    private static final double MOTOR_TICKS_PER_REV = 103.8;

    // Tuning controls
    public static double targetRpm = 1500.0;
    private boolean spinning = false;

    private static final double RPM_STEP_SMALL = 50.0;
    private static final double RPM_STEP_LARGE = 200.0;

    // "Ready" indicator (purely for convenience)
    private static final double READY_TOL_RPM = 100.0;
    private static final int READY_STABLE_LOOPS = 6;
    private int readyCount = 0;

    @Override
    public void runOpMode() {
        rightOuttake = hardwareMap.get(DcMotorEx.class, "rightOutake");
        leftOuttake  = hardwareMap.get(DcMotorEx.class, "leftOutake");

        // Keep the same directions you used in your earlier test file (adjust if needed)
        rightOuttake.setDirection(DcMotor.Direction.REVERSE);
        leftOuttake.setDirection(DcMotor.Direction.FORWARD);

        rightOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Flywheels usually feel best on FLOAT
        rightOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("Shooter RPM Tuner (Basic)");
        telemetry.addLine("A: toggle spin  |  B: stop");
        telemetry.addLine("Dpad Up/Down: +/-50 RPM  |  Dpad Right/Left: +/-200 RPM");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean prevA = false, prevB = false;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (a && !prevA) spinning = !spinning;
            if (b && !prevB) {
                spinning = false;
                setShooterRpm(0);
            }

            if (up && !prevUp) targetRpm += RPM_STEP_SMALL;
            if (down && !prevDown) targetRpm = Math.max(0, targetRpm - RPM_STEP_SMALL);

            if (right && !prevRight) targetRpm += RPM_STEP_LARGE;
            if (left && !prevLeft) targetRpm = Math.max(0, targetRpm - RPM_STEP_LARGE);

            prevA = a; prevB = b;
            prevUp = up; prevDown = down; prevLeft = left; prevRight = right;

            if (spinning) {
                setShooterRpm(targetRpm);
            } else {
                setShooterRpm(0);
                readyCount = 0;
            }

            double rRpm = ticksPerSecToRpm(Math.abs(rightOuttake.getVelocity()));
            double lRpm = ticksPerSecToRpm(Math.abs(leftOuttake.getVelocity()));
            double avgRpm = (rRpm + lRpm) / 2.0;

            boolean readyNow = Math.abs(rRpm - targetRpm) < READY_TOL_RPM
                    && Math.abs(lRpm - targetRpm) < READY_TOL_RPM;

            if (spinning) {
                readyCount = readyNow ? (readyCount + 1) : 0;
            }

            boolean ready = readyCount >= READY_STABLE_LOOPS;

            telemetry.addData("Spinning", spinning);
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Right RPM", "%.0f", rRpm);
            telemetry.addData("Left RPM", "%.0f", lRpm);
            telemetry.addData("Avg RPM", "%.0f", avgRpm);
            telemetry.addData("Ready", ready);
            telemetry.addData("ReadyCount", readyCount);
            telemetry.update();

            sleep(20);
        }

        setShooterRpm(0);
    }

    private void setShooterRpm(double rpm) {
        double tps = rpmToTicksPerSec(rpm);
        rightOuttake.setVelocity(tps);
        leftOuttake.setVelocity(tps);
    }

    private double rpmToTicksPerSec(double rpm) {
        return (rpm * MOTOR_TICKS_PER_REV) / 60.0;
    }

    private double ticksPerSecToRpm(double ticksPerSec) {
        return (ticksPerSec * 60.0) / MOTOR_TICKS_PER_REV;
    }
}
