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
        driveForward(-18, startHeading, 120);
        settle(150);
        turnTo(startHeading, 60);
        settle(150);
        outake();
        pause(1000);
        belt();
        pause(15000);
        strafe(-8, startHeading, 60);
        belt();
        outake();

        // Stop all motors
        setMecanumPowers(0, 0, 0);
    }

}