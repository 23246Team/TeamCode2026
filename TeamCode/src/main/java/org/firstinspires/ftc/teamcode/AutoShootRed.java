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

        driveForward(-30, startHeading, 120);
        settle(150);
        turnTo(startHeading, 60);
        settle(150);
        outake();
        pause(1000);
        belt();
        pause(15000);
        strafe(10, startHeading, 60);
        belt();
        outake();

        setMecanumPowers(0, 0, 0);
    }




}