package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.camera.AprilMcTagger;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;

@Utility(name = "April Tag Testing")
public class AprilTagTesting extends LinearOpMode {

    @Override
    // ingonred april tags thingies
    public void runOpMode() throws InterruptedException {
        AprilMcTagger aprilMcTagger = new AprilMcTagger(hardwareMap, true);
        waitForStart();
        while(opModeIsActive())
        {
            ArrayList<AprilTagDetection> d = aprilMcTagger.update();
            telemetry.addData("Tags Visible: ", d.size());
            for(AprilTagDetection detection: d)
            {
                telemetry.addData("ID: ", ((AprilTagSingleDetection)detection).id);
                telemetry.addData("ftc Pose", detection.ftcPose);
            }
            telemetry.addData("Tip status", aprilMcTagger.status().name());
            telemetry.addData("Height", aprilMcTagger.getHeight());
            Pose2d pose = aprilMcTagger.robotLocalization();
            telemetry.addData("Pose", "(%.2f, %.2f, %.2f)", pose.position.x, pose.position.y, Math.toDegrees(pose.heading.log()));
            telemetry.update();
        }
        aprilMcTagger.stop();
    }

}
