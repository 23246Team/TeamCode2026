package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red leave", group = "Auto")
public class AutoShootRedsimple extends BaseAutoShoot {



    @Override
    public void runOpMode() {
        initializeRobot();
        setupDashboard();
        publishInitialTelemetry();

        double startHeading = imuHeadingDeg();

        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();
pause(250000);
    strafe( 10, startHeading, 1);
settle(150);
}}