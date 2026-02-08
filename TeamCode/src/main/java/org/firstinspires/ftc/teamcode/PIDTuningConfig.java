package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * PID tuning parameters for drive control.
 */
@Config
public class PIDTuningConfig {
    // PID gains
    public static double kP_DIST = 0.06;  // distance controller
    public static double kP_HOLD = 0.09;  // heading hold while driving/strafe
    public static double kP_TURN = 1.2;   // turn controller

    // Max power outputs
    public static double MAX_DRIVE = 0.40;
    public static double MAX_STRAFE = 0.55;
    public static double MAX_TURN = 0.25;

    // Tolerances
    public static double DIST_TOL_IN = 0.5;   // distance tolerance (inches)
    public static double HEAD_TOL_DEG = 2.0;  // heading tolerance (degrees)

    private PIDTuningConfig() {
        // Prevent instantiation
    }
}

