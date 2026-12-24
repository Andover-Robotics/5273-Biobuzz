package org.firstinspires.ftc.teamcode.subsystems.camera;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.ball.BallBlobPipeline;
import org.firstinspires.ftc.teamcode.subsystems.ball.BallDetectorPipeline;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;

@Config
public class BallDetection {
    private final VisionPortal portal;
    private final BallDetectorPipeline pipeline;

    private final double[] xy = {0, 0};

    public BallDetection(HardwareMap map) {
        pipeline = new BallDetectorPipeline();

        portal = new VisionPortal.Builder()
                .setCamera(map.get(WebcamName.class, "webcam"))
                .setCameraResolution(new Size(BallDetectorPipeline.WIDTH, BallDetectorPipeline.HEIGHT))
                .addProcessor(pipeline)
                .enableLiveView(true)
                .build();
    }

    public void update() {
        BallBlobPipeline.BallBlob yellow = pipeline.bestOf(BallBlobPipeline.BallColor.YELLOW);
        if (yellow != null) {
            // Something something PID (or even better convert this to robot pose somehow and use native Roadrunner methods,
            // it should be doable because the SDK can do this for AprilTags)
            // Given the camera's viewing direction and viewing volume it should be certainly possible (the way the balls are viewed on the camera screen
            // is fixed, so center can be unprojected into 3d camera space and then transformed into robot coordinate system)
            xy[0] = yellow.cxNorm;
            xy[1] = yellow.cyNorm;
        }
    }

    public double[] getPosition() { return xy; }

    public void stop() { portal.close(); }
}
