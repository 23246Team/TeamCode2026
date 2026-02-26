package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue", group = "Auto")
public class AutoShootBlue extends BaseAutoShoot {

    @Override
    public void runOpMode() {
        // Initialize the robot and dashboard
        initializeRobot();
        setupDashboard();
        publishInitialTelemetry();

        double startHeading = imuHeadingDeg();

        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();

        // Autonomous sequence
        driveForward(-35, startHeading, 120);
        settle(150);
        turnTo(startHeading, 60);
        settle(150);
        outake();
        pause(1000);
        belt();
        intake();
        pause(12000);
        belt();
        outake();
        intake();

        // Stop all motors
        setMecanumPowers(0, 0, 0);
    }

}