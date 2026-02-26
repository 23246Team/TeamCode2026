package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red", group = "Auto")
public class AutoShootRed extends BaseAutoShoot {



    @Override
    public void runOpMode() {
        initializeRobot();
        setupDashboard();
        publishInitialTelemetry();

        double startHeading = imuHeadingDeg();

        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();

        driveForward(-35, startHeading, 120);
        settle(150);
        turnTo(startHeading, 60);
        settle(150);
        outake();
        pause(1000);
        belt();
        intake();
        pause(12000);
        driveForward(20, startHeading, 120);
        belt();
        outake();
        intake();

        // Stop all motors
        setMecanumPowers(0, 0, 0);




}}