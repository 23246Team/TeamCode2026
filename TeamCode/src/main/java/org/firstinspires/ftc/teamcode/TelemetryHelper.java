package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;

/**
 * Helper class for dashboard setup and telemetry management.
 */
public class TelemetryHelper {
    private final org.firstinspires.ftc.robotcore.external.Telemetry opModeTelemetry;
    private final FtcDashboard dashboard;
    private final org.firstinspires.ftc.robotcore.external.Telemetry dashboardTelemetry;

    // Drive encoder constants
    public static final double TICKS_PER_INCH_PAR0 = 336.9;
    public static final double TICKS_PER_INCH_PAR1 = 336.9;
    public static final double TICKS_PER_INCH_PERP = 336.9;

    /**
     * Creates a new TelemetryHelper with the given opMode telemetry.
     *
     * @param opModeTelemetry The telemetry object from the OpMode
     */
    public TelemetryHelper(org.firstinspires.ftc.robotcore.external.Telemetry opModeTelemetry) {
        this.opModeTelemetry = opModeTelemetry;
        this.dashboard = FtcDashboard.getInstance();
        this.dashboardTelemetry = dashboard.getTelemetry();
        dashboard.setTelemetryTransmissionInterval(25);
    }

    /**
     * Publishes initial drive and PID configuration values to telemetry.
     */
    public void publishInitialTelemetry() {
        tAdd("TICKS_PER_INCH_PAR0", TICKS_PER_INCH_PAR0);
        tAdd("TICKS_PER_INCH_PAR1", TICKS_PER_INCH_PAR1);
        tAdd("TICKS_PER_INCH_PERP", TICKS_PER_INCH_PERP);
        tAdd("kP_DIST", PIDTuningConfig.kP_DIST);
        tAdd("kP_HOLD", PIDTuningConfig.kP_HOLD);
        tAdd("kP_TURN", PIDTuningConfig.kP_TURN);
        tAdd("HEAD_TOL_DEG", PIDTuningConfig.HEAD_TOL_DEG);
        tUpdate();
    }

    /**
     * Adds a key-value pair to both the opMode and dashboard telemetry.
     *
     * @param caption The caption/key for the telemetry data
     * @param value   The value to display
     */
    public void tAdd(String caption, Object value) {
        opModeTelemetry.addData(caption, value);
        if (dashboardTelemetry != null) {
            dashboardTelemetry.addData(caption, value);
        }
    }

    /**
     * Updates both the opMode and dashboard telemetry.
     */
    public void tUpdate() {
        opModeTelemetry.update();
        if (dashboardTelemetry != null) {
            dashboardTelemetry.update();
        }
    }

    /**
     * Gets the FtcDashboard instance.
     *
     * @return The FtcDashboard instance
     */
    public FtcDashboard getDashboard() {
        return dashboard;
    }
}
