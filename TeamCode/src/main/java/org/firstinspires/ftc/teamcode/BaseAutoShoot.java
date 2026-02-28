package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.PIDTuningConfig.shoot_rpm;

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
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

// Added imports for AprilTag support
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import java.util.List;

public abstract class BaseAutoShoot extends LinearOpMode {

    // --- Constants ---
    public static final double TICKS_PER_INCH_PAR0 = 336.9;
    public static final double TICKS_PER_INCH_PAR1 = 336.9;
    public static final double TICKS_PER_INCH_PERP = 336.9;

    private static final double MOTOR_TICKS_PER_REV = 103.8;
    public static double targetRpm = 1500.0;
    public static double targetRpm2 = 1200.0;

    private Position cameraPosition = new Position(DistanceUnit.INCH,
            0, 0, 0, 0);
    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
            0, -90, 0, 0);


   // --- Hardware ---
   protected DcMotorEx frontLeftDrive;
    protected DcMotorEx backLeftDrive;
    protected DcMotorEx frontRightDrive;
    protected DcMotorEx backRightDrive;
    protected DcMotorEx intakeMotor;
    protected DcMotorEx rightOuttake;
    protected DcMotorEx leftOuttake;
    protected DcMotorEx lift;
    private CRServo outtakeServo;
    private CRServo intakeServo;
    protected CRServo belt;
    private IMU imu;
    protected OverflowEncoder par0;
    OverflowEncoder par1;
    protected OverflowEncoder perp;

    // --- State ---
    protected final ElapsedTime runtime = new ElapsedTime();
    private boolean toggleBelt = false;
    private boolean toggleOutake = false;
    private boolean toggleIntake = false;

    // Add AprilTag helper instance (ready to init)
    protected final AprilTagHelper aprilTagHelper = new AprilTagHelper();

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
        par0 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "leftBack")));
        par1 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "par1")));
        perp = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "rightBack")));
        par0.setDirection(DcMotorEx.Direction.REVERSE);
        par1.setDirection(DcMotorEx.Direction.REVERSE);
        perp.setDirection(DcMotorEx.Direction.REVERSE);
    }

    protected void initMechanisms() {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        rightOuttake = hardwareMap.get(DcMotorEx.class, "rightOutake");
        leftOuttake = hardwareMap.get(DcMotorEx.class, "leftOutake");
        outtakeServo = hardwareMap.get(CRServo.class, "outakeServo");
        intakeServo = hardwareMap.get(CRServo.class, "intakeServo");
        belt = hardwareMap.get(CRServo.class, "beltServo");
        lift = hardwareMap.get(DcMotorEx.class, "par1");

        rightOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightOuttake.setDirection(DcMotor.Direction.REVERSE);
        leftOuttake.setDirection(DcMotor.Direction.FORWARD);
        rightOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // --- Movement Methods ---
    // java
    public void squareToTag(int targetId, double targetLatIn, double targetDistIn, double targetYawDeg, double timeoutSec) {
        // Gains (tune)
        double kTurn = 0.02;
        double kStrafe = 0.02;
        double kForward = 0.02;

        // Limits
        double maxTurn = 0.40;
        double maxStrafe = 0.35;
        double maxForward = 0.30;

        // Tolerances
        double yawTolDeg = 1.0;
        double latTolIn = 0.5;
        double distTolIn = 0.5;

        // Dropout handling
        long lastSeenMs = 0;
        final long holdMs = 250;
        final long searchAfterMs = 350;
        final double searchTurn = 0.15;
        final int requiredStableFrames = 5;

        double lastYawErr = 0.0;
        double lastLatErr = 0.0;
        double lastDistErr = 0.0;
        int stableFrames = 0;

        long start = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - start) < timeoutSec * 1000.0) {
            long now = System.currentTimeMillis();

            // Find best detection matching the requested ID (prefer closest z)
            List<AprilTagDetection> detections = aprilTagHelper.getDetections();
            AprilTagDetection best = null;
            double bestZ = Double.MAX_VALUE;

            if (detections != null && !detections.isEmpty()) {
                for (AprilTagDetection d : detections) {
                    if (d == null || d.ftcPose == null) continue;
                    if (d.id != targetId) continue;
                    if (d.ftcPose.z < bestZ) {
                        bestZ = d.ftcPose.z;
                        best = d;
                    }
                }
            }

            boolean seenThisLoop = (best != null && best.ftcPose != null);

            if (seenThisLoop) {
                // compute errors: positive = robot is right / too far / tag yaw positive
                lastYawErr  = wrapAngleDeg(best.ftcPose.yaw - targetYawDeg);       // deg
                lastLatErr  = best.ftcPose.x - targetLatIn;                        // inches
                lastDistErr = best.ftcPose.z - targetDistIn;                       // inches (positive = too far)
                lastSeenMs = now;
            }

            // If never seen yet, search by turning
            if (lastSeenMs == 0) {
                setMecanumPowers(0, 0, searchTurn);
                continue;
            }

            long sinceSeen = now - lastSeenMs;

            double yawErr = lastYawErr;
            double latErr = lastLatErr;
            double distErr = lastDistErr;

            double forwardCmd = 0.0;
            double strafeCmd = 0.0;
            double turnCmd = 0.0;

            if (sinceSeen <= holdMs) {
                // short dropout: continue correcting
                turnCmd = clamp(kTurn * yawErr, -maxTurn, maxTurn);
                strafeCmd = clamp(kStrafe * latErr, -maxStrafe, maxStrafe);
                forwardCmd = clamp(kForward * distErr, -maxForward, maxForward);
            } else if (sinceSeen <= searchAfterMs) {
                // medium dropout: freeze translation, keep heading correction
                turnCmd = clamp(kTurn * yawErr, -maxTurn, maxTurn);
                strafeCmd = 0.0;
                forwardCmd = 0.0;
                stableFrames = 0;
            } else {
                // long dropout: actively search by turning toward last yaw sign
                double dir = (yawErr >= 0) ? 1.0 : -1.0;
                turnCmd = dir * searchTurn;
                strafeCmd = 0.0;
                forwardCmd = 0.0;
                stableFrames = 0;
            }

            setMecanumPowers(forwardCmd, strafeCmd, turnCmd);

            // require several consecutive good frames
            if (seenThisLoop &&
                    Math.abs(yawErr) < yawTolDeg &&
                    Math.abs(latErr) < latTolIn &&
                    Math.abs(distErr) < distTolIn) {
                stableFrames++;
            } else if (seenThisLoop) {
                stableFrames = 0;
            }

            if (stableFrames >= requiredStableFrames) break;
        }

        setMecanumPowers(0, 0, 0);
    }

    /** convenience overload: no yaw target (keep tag-facing) */
    public void squareToTag(int targetId, double targetLatIn, double targetDistIn, double timeoutSec) {
        squareToTag(targetId, targetLatIn, targetDistIn, 0.0, timeoutSec);
    }

    protected void driveForward(double inches, double holdHeading, double timeoutSec) {
        driveForward(inches, holdHeading, timeoutSec, PIDTuningConfig.MAX_DRIVE);
    }

    // new driveForward with maxSpeed argument
    protected void driveForward(double inches, double holdHeading, double timeoutSec, double maxSpeed) {
        int start0 = par0.getPositionAndVelocity().position;
        int start1 = par1.getPositionAndVelocity().position;
        double startTime = runtime.seconds();

        while (opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            int p0 = par0.getPositionAndVelocity().position;

            double d0 = (p0 - start0) / TICKS_PER_INCH_PAR0;
            double remaining = inches - (d0);

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double fwd = clamp(remaining * PIDTuningConfig.kP_DIST, -maxSpeed, maxSpeed);
            double headingErr = wrapAngleDeg(holdHeading - imuHeadingDeg());
            double turn = clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            tAdd("mode", "driveForward");
            tAdd("remaining_in", remaining);
            tAdd("headingErr_deg", headingErr);
            tAdd("maxSpeed", maxSpeed);
            tUpdate();

            setMecanumPowers(fwd, 0, turn);
        }

        setMecanumPowers(0, 0, 0);
    }

    // strafe overload (preserves old signature)
    protected void strafe(double inches, double holdHeading, double timeoutSec) {
        strafe(inches, holdHeading, timeoutSec, PIDTuningConfig.MAX_STRAFE);
    }

    // new strafe with maxSpeed argument
    protected void strafe(double inches, double holdHeading, double timeoutSec, double maxSpeed) {
        int startP = perp.getPositionAndVelocity().position;
        double startTime = runtime.seconds();

        while (opModeIsActive() && (runtime.seconds() - startTime) < timeoutSec) {
            int pp = perp.getPositionAndVelocity().position;

            double traveled = (pp - startP) / TICKS_PER_INCH_PERP;
            double remaining = inches - traveled;

            if (Math.abs(remaining) <= PIDTuningConfig.DIST_TOL_IN) break;

            double str = clamp(remaining * PIDTuningConfig.kP_DIST, -maxSpeed, maxSpeed);
            double headingErr = wrapAngleDeg(holdHeading - imuHeadingDeg());
            double turn = clamp(PIDTuningConfig.kP_HOLD * headingErr, -PIDTuningConfig.MAX_TURN, PIDTuningConfig.MAX_TURN);

            tAdd("mode", "strafe");
            tAdd("remaining_in", remaining);
            tAdd("headingErr_deg", headingErr);
            tAdd("maxSpeed", maxSpeed);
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
        double fl = -axial - lateral + yaw;
        double fr = -axial - lateral - yaw;
        double bl = -axial + lateral + yaw;
        double br = -axial + lateral - yaw;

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
        outake(shoot_rpm);
    }

    protected void outake(double rpm) {
        setShooterRpm(toggleOutake ? 0 : rpm);
        toggleOutake = !toggleOutake;
    }

    protected void intake() {
        intake(1);
    }
    protected void intake(double speed) {
        intakeMotor.setPower(toggleIntake ? 0 : speed);
        toggleIntake = !toggleIntake;
    }

    protected void lift(double power) {
        lift.setPower(power);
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
    // --- State ---

// --- Mechanism Control Methods ---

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
    protected void setShooterRpm(double rpm) {
        double tps = rpmToTicksPerSec(rpm);
        rightOuttake.setVelocity(tps);
        leftOuttake.setVelocity(tps);
    }

    private double rpmToTicksPerSec(double rpm) {
        return (rpm * MOTOR_TICKS_PER_REV) / 60.0;
    }

    // --- End of existing methods ---

    // --- AprilTag helper class ---
    protected class AprilTagHelper {
        private AprilTagProcessor aprilTag;
        protected VisionPortal visionPortal;
        private boolean initialized = false;

        // defaults; override by editing fields below if desired
        private final boolean USE_WEBCAM = true;
        private final String WEBCAM_NAME = "Webcam 1";

        /**
         * Initialize the AprilTag processor and VisionPortal.
         * Safe to call multiple times; subsequent calls are no-ops until closed.
         */
        public void initAprilTag() {
            if (initialized) return;

            // build the AprilTag processor with defaults
            aprilTag = new AprilTagProcessor.Builder()
                    .setCameraPose(cameraPosition, cameraOrientation)
                    .build();

            VisionPortal.Builder builder = new VisionPortal.Builder();

            // choose camera
            if (USE_WEBCAM) {
                builder.setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME));
            } else {
                builder.setCamera(BuiltinCameraDirection.BACK);
            }

            // attach processor and build portal
            builder.addProcessor(aprilTag);
            visionPortal = builder.build();

            initialized = true;
        }

        /**
         * Return latest detections (may be empty).
         */
        public List<AprilTagDetection> getDetections() {
            if (aprilTag == null) return java.util.Collections.emptyList();
            return aprilTag.getDetections();
        }

        /**
         * Helper: if the processor currently sees exactly one tag, return its id.
         * Returns null if no tag or more than one tag is visible.
         */
        public Integer getSingleTagId() {
            List<AprilTagDetection> det = getDetections();
            if (det.size() != 1) return null;
            try {
                return det.get(0).id;
            } catch (Exception e) {
                return null;
            }
        }

        /**
         * Practical function: publish detection info via BaseAutoShoot telemetry helpers.
         * Shows count and per-tag basic info (id, optional metadata, pose summary).
         */
        public void publishDetections() {
            if (!initialized) {
                tAdd("AprilTag", "not initialized");
                tUpdate();
                return;
            }

            List<AprilTagDetection> detections = getDetections();
            tAdd("#AprilTagsDetected", detections.size());

            int idx = 0;
            for (AprilTagDetection d : detections) {
                String p = "Tag" + (idx++);
                tAdd(p + " id", d.id);
                if (d.metadata != null) {
                    tAdd(p + " name", d.metadata.name);
                }
                // pose and center may be null depending on detection; guard lightly
                try {
                    tAdd(p + " XYZ", String.format("%6.1f %6.1f %6.1f", d.ftcPose.x, d.ftcPose.y, d.ftcPose.z));
                    tAdd(p + " PRY", String.format("%6.1f %6.1f %6.1f", d.ftcPose.pitch, d.ftcPose.roll, d.ftcPose.yaw));
                } catch (Exception e) {
                    // fallback to center
                    try {
                        tAdd(p + " center", String.format("%6.0f %6.0f", d.center.x, d.center.y));
                    } catch (Exception ignored) {}
                }
            }
            tUpdate();
        }


        /**
         * Close the camera/vision portal to free CPU when done.
         */
        public void closeCamera() {
            if (visionPortal != null) {
                try {
                    visionPortal.close();
                } catch (Exception ignored) {}
                visionPortal = null;
            }
            aprilTag = null;
            initialized = false;
        }
    }

} // end class
