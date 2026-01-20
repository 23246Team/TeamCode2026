package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public abstract class BaseAutoShoot extends LinearOpMode {

    // --- Constants ---
    public static final double TICKS_PER_INCH_PAR0 = 336.9;
    public static final double TICKS_PER_INCH_PAR1 = 336.9;
    public static final double TICKS_PER_INCH_PERP = 336.9;

    private static final double MOTOR_TICKS_PER_REV = 103.8;
    public static double targetRpm = 1500.0;

   // --- Hardware ---
    private DcMotorEx frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private DcMotorEx intakeMotor, rightOuttake, leftOuttake;
    private CRServo outtakeServo, intakeServo, belt;
    private IMU imu;
    private OverflowEncoder par0, par1, perp;

    // --- State ---
    protected final ElapsedTime runtime = new ElapsedTime();
    private boolean toggleBelt = false;
    private boolean toggleOutake = false;
    private boolean toggleIntake = false;

    // --- Dashboard ---
    protected FtcDashboard dashboard;
    protected org.firstinspires.ftc.robotcore.external.Telemetry dashboardTelemetry;

    // --- Initialization Methods ---
    protected void initializeRobot() {
        initDrive();
        initImu();
        initEncoders();
        initMechanisms();
        setDriveBrake(true);
    }

    protected void setupDashboard() {
        dashboard = FtcDashboard.getInstance();
        dashboardTelemetry = dashboard.getTelemetry();
        dashboard.setTelemetryTransmissionInterval(25);
    }

    protected void publishInitialTelemetry() {
        tAdd("TICKS_PER_INCH_PAR0", TICKS_PER_INCH_PAR0);
        tAdd("TICKS_PER_INCH_PAR1", TICKS_PER_INCH_PAR1);
        tAdd("TICKS_PER_INCH_PERP", TICKS_PER_INCH_PERP);
        tAdd("kP_DIST", PIDTuningConfig.kP_DIST);
        tAdd("kP_HOLD", PIDTuningConfig.kP_HOLD);
        tAdd("kP_TURN", PIDTuningConfig.kP_TURN);
        tAdd("HEAD_TOL_DEG", PIDTuningConfig.HEAD_TOL_DEG);
        tUpdate();
    }

    protected void initDrive() {
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "leftFront");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "leftBack");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "rightFront");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "rightBack");

        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    protected void initImu() {
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters params = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                )
        );
        imu.initialize(params);
        imu.resetYaw();
    }

    protected void initEncoders() {
        par0 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "intakeMotor")));
        par1 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "par1")));
        perp = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "leftOutake")));
        par0.setDirection(DcMotorEx.Direction.REVERSE);
        par1.setDirection(DcMotorEx.Direction.REVERSE);
    }

    protected void initMechanisms() {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        rightOuttake = hardwareMap.get(DcMotorEx.class, "rightOutake");
        leftOuttake = hardwareMap.get(DcMotorEx.class, "leftOutake");
        outtakeServo = hardwareMap.get(CRServo.class, "outakeServo");
        intakeServo = hardwareMap.get(CRServo.class, "intakeServo");
        belt = hardwareMap.get(CRServo.class, "beltServo");

        rightOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightOuttake.setDirection(DcMotor.Direction.REVERSE);
        leftOuttake.setDirection(DcMotor.Direction.FORWARD);
        rightOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // --- Movement Methods ---
    protected void driveForward(double inches, double holdHeading, double timeoutSec) {
        int start0 = par0.getPositionAndVelocity().position;
        int start1 = par1.getPositionAndVelocity().position;
        double startTime = runtime.seconds();

        while (opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            int p0 = par0.getPositionAndVelocity().position;
            int p1 = par1.getPositionAndVelocity().position;

            double d0 = (p0 - start0) / TICKS_PER_INCH_PAR0;
            double d1 = (p1 - start1) / TICKS_PER_INCH_PAR1;

            double traveled = (d0 + d1) / 2.0;
            double remaining = inches - traveled;

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double fwd = clamp(remaining * PIDTuningConfig.kP_DIST, -PIDTuningConfig.MAX_DRIVE, PIDTuningConfig.MAX_DRIVE);
            double headingErr = wrapAngleDeg(holdHeading - imuHeadingDeg());
            double turn = clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            tAdd("mode", "driveForward");
            tAdd("remaining_in", remaining);
            tAdd("headingErr_deg", headingErr);
            tUpdate();

            setMecanumPowers(fwd, 0, turn);
        }

        setMecanumPowers(0, 0, 0);
    }

    protected void strafe(double inches, double holdHeading, double timeoutSec) {
        int startP = perp.getPositionAndVelocity().position;
        double startTime = runtime.seconds();

        while (opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            int pp = perp.getPositionAndVelocity().position;

            double traveled = (pp - startP) / TICKS_PER_INCH_PERP;
            double remaining = inches - traveled;

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double str = clamp(remaining * PIDTuningConfig.kP_DIST, -PIDTuningConfig.MAX_STRAFE, PIDTuningConfig.MAX_STRAFE);
            double headingErr = wrapAngleDeg(imuHeadingDeg() - holdHeading);
            double turn = clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            tAdd("mode", "strafe");
            tAdd("remaining_in", remaining);
            tAdd("headingErr_deg", headingErr);
            tUpdate();

            setMecanumPowers(0, str, turn);
        }

        setMecanumPowers(0, 0, 0);
    }

    protected void turnTo(double targetHeading, double timeoutSec) {
        double startTime = runtime.seconds();

        while (opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            double err = wrapAngleDeg(targetHeading - imuHeadingDeg());
            if (Math.abs(err) <= PIDTuningConfig.HEAD_TOL_DEG) break;

            double turn = clamp(PIDTuningConfig.kP_TURN * err, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            tAdd("mode", "turnTo");
            tAdd("err_deg", err);
            tUpdate();

            setMecanumPowers(0, 0, turn);
        }

        setMecanumPowers(0, 0, 0);
    }

    protected void setMecanumPowers(double axial, double lateral, double yaw) {
        double fl = axial + lateral + yaw;
        double fr = axial - lateral - yaw;
        double bl = axial - lateral + yaw;
        double br = axial + lateral - yaw;

        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        frontLeftDrive.setPower(fl);
        frontRightDrive.setPower(fr);
        backLeftDrive.setPower(bl);
        backRightDrive.setPower(br);
    }

    // --- Mechanism Control Methods ---
    protected void belt() {
        belt.setPower(toggleBelt ? 0 : -1);
        toggleBelt = !toggleBelt;
    }

    protected void outake() {
        setShooterRpm(toggleOutake ? 0 : targetRpm);
        toggleOutake = !toggleOutake;
    }

    private void intake() {
        intakeMotor.setPower(toggleIntake ? 0 : 1);
        toggleIntake = !toggleIntake;
    }

    // --- Utility Methods ---
    protected double imuHeadingDeg() {
        YawPitchRollAngles ypr = imu.getRobotYawPitchRollAngles();
        return ypr.getYaw(AngleUnit.DEGREES);
    }

    protected void setDriveBrake(boolean brake) {
        DcMotor.ZeroPowerBehavior zpb = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        frontLeftDrive.setZeroPowerBehavior(zpb);
        frontRightDrive.setZeroPowerBehavior(zpb);
        backLeftDrive.setZeroPowerBehavior(zpb);
        backRightDrive.setZeroPowerBehavior(zpb);
    }

    protected void settle(long millis) {
        setMecanumPowers(0, 0, 0);
        sleep(millis);
    }

    protected void pause(long millis) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - start) < millis) {
            // idle loop
        }
    }

    private double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private double wrapAngleDeg(double a) {
        while (a > 180.0) a -= 360.0;
        while (a <= -180.0) a += 360.0;
        return a;
    }

    // --- Telemetry Methods ---
    protected void tAdd(String caption, Object value) {
        telemetry.addData(caption, value);
        if (dashboardTelemetry != null) dashboardTelemetry.addData(caption, value);
    }

    private void tAdd(String caption, String fmt, Object... args) {
        telemetry.addData(caption, fmt, args);
        if (dashboardTelemetry != null) dashboardTelemetry.addData(caption, fmt, args);
    }

    protected void tUpdate() {
        telemetry.update();
        if (dashboardTelemetry != null) dashboardTelemetry.update();
    }

    // --- Shooter Velocity Control ---
    private void setShooterRpm(double rpm) {
        double tps = rpmToTicksPerSec(rpm);
        rightOuttake.setVelocity(tps);
        leftOuttake.setVelocity(tps);
    }

    private double rpmToTicksPerSec(double rpm) {
        return (rpm * MOTOR_TICKS_PER_REV) / 60.0;
    }
}
