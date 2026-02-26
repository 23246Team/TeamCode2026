package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Simple teleop that continuously displays odometry encoder ticks/velocities and allows recording.
 * Controls:
 *  - A : toggle continuous logging (append samples to buffer)
 *  - B : save buffer to CSV on /sdcard/FIRST/ and clear buffer
 */
@TeleOp(name = "Odometry Logger", group = "Tools")
public class OdometryLogger extends BaseAutoShoot {

    @Override
    public void runOpMode() {
        // ...existing code...
        // initialize hardware we need (encoders + dashboard)
        initializeRobot(); // safe: initializes encoders used by BaseAutoShoot
        setupDashboard();
        double p0, p1, pp;
        boolean logging = false;
        boolean prevA = false, prevB = false;
        List<String> buffer = new ArrayList<>();
        publishInitialTelemetry();
        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();

        while (opModeIsActive()) {
            // read encoder positions and velocities
            p0 = par0.getPositionAndVelocity().position;
            p1 = par1.getPositionAndVelocity().position;
            pp = perp.getPositionAndVelocity().position;

            long tMillis = System.currentTimeMillis();
            double tSec = runtime.seconds();

            double in0 = p0 / TICKS_PER_INCH_PAR0;
            double in1 = p1 / TICKS_PER_INCH_PAR1;
            double inp = pp / TICKS_PER_INCH_PERP;


            // telemetry
            tAdd("time_s", String.format(Locale.US, "%.3f", tSec));
            tAdd("par0_ticks", p0);
            tAdd("par0_in", String.format(Locale.US, "%.3f", in0));
            tAdd("par1_ticks", p1);
            tAdd("par1_in", String.format(Locale.US, "%.3f", in1));
            tAdd("perp_ticks", pp);
            tAdd("perp_in", String.format(Locale.US, "%.3f", inp));
            tAdd("logging", logging ? "ON (A to toggle, B to save)" : "OFF (A to toggle)");
            tUpdate();

            // handle button rising-edge detection
            boolean curA = gamepad1.a;
            boolean curB = gamepad1.b;

            if (curA && !prevA) {
                logging = !logging;
                tAdd("log_state", logging ? "STARTED" : "STOPPED");
                tUpdate();
            }


            prevA = curA;
            prevB = curB;

            // append to buffer if logging


            sleep(50); // reduce loop rate
        }



    }

    // Helper to save to /sdcard/FIRST/odometry_YYYYMMDD_HHMMSS.csv


}

