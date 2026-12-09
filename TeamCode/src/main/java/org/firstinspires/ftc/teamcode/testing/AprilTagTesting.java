package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.Camera.AprilMcTagger;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import java.util.List;

@Utility(name = "April Tag Testing")
public class AprilTagTesting extends LinearOpMode {

    @Override
    // ingonred april tags thingies
    public void runOpMode() throws InterruptedException {
        AprilMcTagger aprilMcTagger = new AprilMcTagger(hardwareMap, true);
        waitForStart();
        while(opModeIsActive())
        {
            List<AprilTagDetection> detections = aprilMcTagger.getDetections();
            telemetry.addData("Tags Visible: ", detections.size());
            for(AprilTagDetection detection: detections)
            {
                telemetry.addData("ID: ", ((AprilTagSingleDetection)detection).id);
                telemetry.addData("ftc Pose", detection.ftcPose);
            }
            telemetry.update();

        }
        aprilMcTagger.visionPortal.close();
    }

}
