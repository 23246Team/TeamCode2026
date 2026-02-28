package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue leave", group = "Auto")
public class AutoShootBluesimple extends BaseAutoShoot {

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
        pause(250000);
        strafe(-10, startHeading, 2);
        settle(150);
    }}