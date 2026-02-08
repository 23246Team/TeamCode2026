package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Blue", group = "Auto")
public class AutoShootBlue extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();
    private DriveHardware driveHardware;
    private TelemetryHelper telemetryHelper;
    private DriveController driveController;

    @Override
    public void runOpMode() {
        // Initialize hardware and helpers
        driveHardware = new DriveHardware();
        driveHardware.initializeHardware(hardwareMap);

        telemetryHelper = new TelemetryHelper(telemetry);
        telemetryHelper.publishInitialTelemetry();

        driveController = new DriveController(driveHardware, telemetryHelper, this, runtime);

        double startHeading = driveHardware.imuHeadingDeg();

        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();

        // Drive-only autonomous sequence
        driveController.driveForward(-18, startHeading, 120);
        driveController.settle(150);
        driveController.turnTo(startHeading, 60);
        driveController.settle(150);
        driveController.strafe(-8, startHeading, 60);

        // Stop all motors
        driveHardware.setMecanumPowers(0, 0, 0);
    }
}