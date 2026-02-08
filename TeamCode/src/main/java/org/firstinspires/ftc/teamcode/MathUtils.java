package org.firstinspires.ftc.teamcode;

/**
 * Pure static math utility methods for common operations.
 */
public class MathUtils {

    /**
     * Clamps a value between a minimum and maximum.
     *
     * @param value The value to clamp
     * @param min   The minimum allowed value
     * @param max   The maximum allowed value
     * @return The clamped value
     */
    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /**
     * Wraps an angle in degrees to the range (-180, 180].
     *
     * @param angleDeg The angle in degrees
     * @return The wrapped angle in the range (-180, 180]
     */
    public static double wrapAngleDeg(double angleDeg) {
        while (angleDeg > 180.0) angleDeg -= 360.0;
        while (angleDeg <= -180.0) angleDeg += 360.0;
        return angleDeg;
    }

    private MathUtils() {
        // Prevent instantiation
    }
}
