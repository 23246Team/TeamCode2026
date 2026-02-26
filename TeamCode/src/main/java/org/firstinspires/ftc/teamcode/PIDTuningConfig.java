package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class PIDTuningConfig {
    // distance controller
    public static double kP_DIST = 0.06;
    public static double shoot_rpm = 1500;
    // heading hold while driving/strafe
    public static double kP_HOLD = 0.05;
    // turn controller
    public static double kP_TURN = 0.4;
    public static double turn_speed = 0.25;
    public static double turnAmount = -45.0;

    // max outputs
    public static double MAX_DRIVE = 0.40;
    public static double MAX_STRAFE = 0.55;
    public static double MAX_TURN = 0.25;

    // tolerances (degrees / inches)
    public static double DIST_TOL_IN = 0.5;
    public static double HEAD_TOL_DEG = 2.0;
    public static double belt_speed = 1;
}

