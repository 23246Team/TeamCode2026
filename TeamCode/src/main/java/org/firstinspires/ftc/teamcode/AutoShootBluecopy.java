package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous(name = "Blue2", group = "Auto")
public class AutoShootBluecopy extends BaseAutoShoot {

    @Override
    public void runOpMode() {
        // Initialize the robot and dashboard
        initializeRobot();
        setupDashboard();
        publishInitialTelemetry();
        AprilTagHelper test = new AprilTagHelper();
        test.initAprilTag();
        List<AprilTagDetection> tagID = null;
        double startHeading = imuHeadingDeg();

        waitForStart();
        if (isStopRequested()) return;

        runtime.reset();

        // Autonomous sequence
        driveForward(-26, startHeading, 1.18 );
        settle(150);
        turnTo(startHeading, 60);
        settle(150);
        outake(1400);
        pause(1000);
        intake();
        pause(2300);
        outake();
        intake();

       //ball set 1 PPG

        turnTo(180, 10);
        strafe(47, 180, 5);
        tagID = test.getDetections();
        tAdd("Tag ID", tagID);
        tUpdate();
        settle(150);
        intake();
        driveForward(-42, 180, 4);
        pause(1000);
        intake();
        settle(150);
        driveForward(39, 180, 10, 0.3);
        turnTo(-45, 10);
        driveForward(6,-45, 10);
        settle(150);
        outake();
        pause(1000);
        intake();
        pause(2300);
        outake();
        intake();

        //ball set 2 PGP from after shooting
        turnTo(180, 10);
        strafe(27, 180 , 5);
        //ball set 2 PGP
/*

        //ball set 3 GPP
        turnTo(180, 10);
        strafe(102, 180 , 5);
        settle(150);
        intake();
        driveForward(-35, 180, 10);
        settle(150);
        driveForward(35, 180, 10);
        settle(150);
        strafe(-102, 180 , 5);
        settle(150);
        turnTo(startHeading, 10);
        outake();
        pause(1000);
        intake();
        pause(2300);
        outake();
        intake();
       //line up for emptying
        turnTo(90, 10);
        driveForward(-71, 90, 10);
        strafe(40, 90,5);
        */

        // Stop all motors
        setMecanumPowers(0, 0, 0);
    }

}