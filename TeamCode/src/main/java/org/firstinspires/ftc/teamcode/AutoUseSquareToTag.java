package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// java
@Autonomous(name = "Sqaure", group = "Auto")
public class AutoUseSquareToTag extends BaseAutoShoot {
    @Override

    public void runOpMode() throws InterruptedException {
        // init robot hardware and dashboard
        initializeRobot();
        setupDashboard();
        publishInitialTelemetry();

        // init AprilTag system (in `BaseAutoShoot.java`)
        aprilTagHelper.initAprilTag();

        // Optional: preview detections on driver station before start
        while (!isStarted() && !isStopRequested()) {
            aprilTagHelper.publishDetections(); // uses BaseAutoShoot telemetry helpers
            sleep(50);
        }

        // Wait for start (LinearOpMode)
        waitForStart();
        if (!opModeIsActive()) return;

        // Example: square to tag id=1, lateral 0 in, distance 24 in, allow up to 5 seconds
        squareToTag(24, 0.0, 24.0, 5.0);

        // Example with yaw target: tag id=2, lateral +3 in (right), distance 30 in, target yaw 0 deg
        squareToTag(24, 3.0, 30.0, 0.0, 6.0);

        // Do other actions...

        // When done, free camera resources
        aprilTagHelper.closeCamera();
    }
}

