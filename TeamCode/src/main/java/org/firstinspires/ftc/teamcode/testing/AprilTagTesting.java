package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.camera.BallDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;

@Utility(name = "April Tag Testing")
public class AprilTagTesting extends LinearOpMode {

    @Override
    // ingonred april tags thingies
    public void runOpMode() throws InterruptedException {
        BallDetection aprilMcTagger = new BallDetection(hardwareMap);
        waitForStart();
        while(opModeIsActive())
        {
            aprilMcTagger.update();
            telemetry.addData("Pose", "(%.2f, %.2f)", aprilMcTagger.getPosition()[0], aprilMcTagger.getPosition()[1]);
            telemetry.update();
        }
        aprilMcTagger.stop();
    }

}
