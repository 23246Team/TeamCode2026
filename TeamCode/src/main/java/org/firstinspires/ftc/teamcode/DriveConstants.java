package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * Drive constants for encoder calibration and configuration.
 */
@Config
public class DriveConstants {
    // Drive encoder constants (ticks per inch)
    public static double TICKS_PER_INCH_PAR0 = 336.9;
    public static double TICKS_PER_INCH_PAR1 = 336.9;
    public static double TICKS_PER_INCH_PERP = 336.9;

    private DriveConstants() {
        // Prevent instantiation
    }
}
