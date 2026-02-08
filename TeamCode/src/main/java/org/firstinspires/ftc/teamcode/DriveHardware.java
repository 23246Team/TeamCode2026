package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Encapsulates all drive hardware: motors, IMU, and encoders.
 * Provides initialization methods and accessors.
 */
public class DriveHardware {
    private DcMotorEx frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private IMU imu;
    private OverflowEncoder par0, par1, perp;

    /**
     * Initializes all drive hardware components.
     *
     * @param hardwareMap The hardware map from the OpMode
     */
    public void initializeHardware(HardwareMap hardwareMap) {
        initDrive(hardwareMap);
        initImu(hardwareMap);
        initEncoders(hardwareMap);
        setDriveBrake(true);
    }

    /**
     * Initializes the four drive motors.
     */
    private void initDrive(HardwareMap hardwareMap) {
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

    /**
     * Initializes the IMU.
     */
    private void initImu(HardwareMap hardwareMap) {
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

    /**
     * Initializes the three dead-wheel encoders (par0, par1, perp).
     */
    private void initEncoders(HardwareMap hardwareMap) {
        par0 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "intakeMotor")));
        par1 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "par1")));
        perp = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "leftOutake")));
        par0.setDirection(DcMotorEx.Direction.REVERSE);
        par1.setDirection(DcMotorEx.Direction.REVERSE);
    }

    /**
     * Sets brake or float behavior for all drive motors.
     *
     * @param brake true for brake mode, false for float mode
     */
    public void setDriveBrake(boolean brake) {
        DcMotor.ZeroPowerBehavior zpb = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        frontLeftDrive.setZeroPowerBehavior(zpb);
        frontRightDrive.setZeroPowerBehavior(zpb);
        backLeftDrive.setZeroPowerBehavior(zpb);
        backRightDrive.setZeroPowerBehavior(zpb);
    }

    /**
     * Sets mecanum drive powers for all four motors.
     *
     * @param axial   Forward/backward power
     * @param lateral Left/right strafe power
     * @param yaw     Turning power
     */
    public void setMecanumPowers(double axial, double lateral, double yaw) {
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

    /**
     * Gets the current IMU heading in degrees.
     *
     * @return The yaw angle in degrees
     */
    public double imuHeadingDeg() {
        YawPitchRollAngles ypr = imu.getRobotYawPitchRollAngles();
        return ypr.getYaw(AngleUnit.DEGREES);
    }

    /**
     * Gets the par0 encoder.
     *
     * @return The par0 encoder
     */
    public OverflowEncoder getPar0() {
        return par0;
    }

    /**
     * Gets the par1 encoder.
     *
     * @return The par1 encoder
     */
    public OverflowEncoder getPar1() {
        return par1;
    }

    /**
     * Gets the perp encoder.
     *
     * @return The perp encoder
     */
    public OverflowEncoder getPerp() {
        return perp;
    }
}
