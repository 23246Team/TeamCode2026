package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Drive controller that provides high-level movement commands using DriveHardware.
 * Implements PID-based control for forward, strafe, and turn movements.
 */
public class DriveController {
    private final DriveHardware hardware;
    private final TelemetryHelper telemetry;
    private final LinearOpMode opMode;
    private final ElapsedTime runtime;

    /**
     * Creates a new DriveController.
     *
     * @param hardware  The drive hardware instance
     * @param telemetry The telemetry helper instance
     * @param opMode    The LinearOpMode instance (for opModeIsActive checks)
     * @param runtime   The runtime timer
     */
    public DriveController(DriveHardware hardware, TelemetryHelper telemetry, LinearOpMode opMode, ElapsedTime runtime) {
        this.hardware = hardware;
        this.telemetry = telemetry;
        this.opMode = opMode;
        this.runtime = runtime;
    }

    /**
     * Drives forward a specified distance while holding a heading.
     *
     * @param inches      Distance to drive in inches (positive = forward, negative = backward)
     * @param holdHeading Heading in degrees to maintain
     * @param timeoutSec  Maximum time allowed in seconds
     */
    public void driveForward(double inches, double holdHeading, double timeoutSec) {
        PositionVelocityPair pv0Start = hardware.getPar0().getPositionAndVelocity();
        PositionVelocityPair pv1Start = hardware.getPar1().getPositionAndVelocity();
        int start0 = pv0Start.position;
        int start1 = pv1Start.position;
        double startTime = runtime.seconds();

        while (opMode.opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            PositionVelocityPair pv0 = hardware.getPar0().getPositionAndVelocity();
            PositionVelocityPair pv1 = hardware.getPar1().getPositionAndVelocity();
            int p0 = pv0.position;
            int p1 = pv1.position;

            double d0 = (p0 - start0) / TelemetryHelper.TICKS_PER_INCH_PAR0;
            double d1 = (p1 - start1) / TelemetryHelper.TICKS_PER_INCH_PAR1;

            double traveled = (d0 + d1) / 2.0;
            double remaining = inches - traveled;

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double fwd = MathUtils.clamp(remaining * PIDTuningConfig.kP_DIST, -PIDTuningConfig.MAX_DRIVE, PIDTuningConfig.MAX_DRIVE);
            double headingErr = MathUtils.wrapAngleDeg(holdHeading - hardware.imuHeadingDeg());
            double turn = MathUtils.clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            telemetry.tAdd("mode", "driveForward");
            telemetry.tAdd("remaining_in", remaining);
            telemetry.tAdd("headingErr_deg", headingErr);
            telemetry.tUpdate();

            hardware.setMecanumPowers(fwd, 0, turn);
        }

        hardware.setMecanumPowers(0, 0, 0);
    }

    /**
     * Strafes (moves sideways) a specified distance while holding a heading.
     *
     * @param inches      Distance to strafe in inches (positive = right, negative = left)
     * @param holdHeading Heading in degrees to maintain
     * @param timeoutSec  Maximum time allowed in seconds
     */
    public void strafe(double inches, double holdHeading, double timeoutSec) {
        PositionVelocityPair pvStart = hardware.getPerp().getPositionAndVelocity();
        int startP = pvStart.position;
        double startTime = runtime.seconds();

        while (opMode.opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            PositionVelocityPair pv = hardware.getPerp().getPositionAndVelocity();
            int pp = pv.position;

            double traveled = (pp - startP) / TelemetryHelper.TICKS_PER_INCH_PERP;
            double remaining = inches - traveled;

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double str = MathUtils.clamp(remaining * PIDTuningConfig.kP_DIST, -PIDTuningConfig.MAX_STRAFE, PIDTuningConfig.MAX_STRAFE);
            double headingErr = MathUtils.wrapAngleDeg(hardware.imuHeadingDeg() - holdHeading);
            double turn = MathUtils.clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            telemetry.tAdd("mode", "strafe");
            telemetry.tAdd("remaining_in", remaining);
            telemetry.tAdd("headingErr_deg", headingErr);
            telemetry.tUpdate();

            hardware.setMecanumPowers(0, str, turn);
        }

        hardware.setMecanumPowers(0, 0, 0);
    }

    /**
     * Turns to a target heading.
     *
     * @param targetHeading Target heading in degrees
     * @param timeoutSec    Maximum time allowed in seconds
     */
    public void turnTo(double targetHeading, double timeoutSec) {
        double startTime = runtime.seconds();

        while (opMode.opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            double err = MathUtils.wrapAngleDeg(targetHeading - hardware.imuHeadingDeg());
            if (Math.abs(err) <= PIDTuningConfig.HEAD_TOL_DEG) break;

            double turn = MathUtils.clamp(PIDTuningConfig.kP_TURN * err, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            telemetry.tAdd("mode", "turnTo");
            telemetry.tAdd("err_deg", err);
            telemetry.tUpdate();

            hardware.setMecanumPowers(0, 0, turn);
        }

        hardware.setMecanumPowers(0, 0, 0);
    }

    /**
     * Stops all motors and waits for a specified time.
     *
     * @param millis Time to wait in milliseconds
     */
    public void settle(long millis) {
        hardware.setMecanumPowers(0, 0, 0);
        opMode.sleep(millis);
    }

    /**
     * Pauses execution for a specified time while checking if the opMode is still active.
     *
     * @param millis Time to pause in milliseconds
     */
    public void pause(long millis) {
        long start = System.currentTimeMillis();
        while (opMode.opModeIsActive() && (System.currentTimeMillis() - start) < millis) {
            // idle loop
        }
    }
}
