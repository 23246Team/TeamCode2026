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
        outake(1300);
        pause(1000);
        intake();
        pause(2300);
        outake();
        intake();

       //ball set 1 PPG

        turnTo(180, 10);
        strafe(-7, 180,1,1);
        strafe(40, 180, 5,1);
        strafe(10, 180, 5,0.5);
        turnTo(180,2);
        intake();
        driveForward(-42, 180, 4,0.3);
        pause(1500);
        intake();
        intake(-0.5);
        outake(-1600);
        pause(700);
        intake();
        outake();
        settle(150);
        driveForward(39, 180, 10, 0.3);
        turnTo(-45, 10);
        driveForward(14,-45, 10);
        outake(1400);
        settle(150);
        pause(1200);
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