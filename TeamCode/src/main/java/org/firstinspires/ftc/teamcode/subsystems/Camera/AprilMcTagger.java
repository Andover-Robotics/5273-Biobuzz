package org.firstinspires.ftc.teamcode.subsystems.Camera;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.limelight.AprilTag;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

@Config
public class AprilMcTagger {
    private final AprilTagProcessor aprilTagProcessor;
    // Tags seen by the "closer" or "farther" of the position to the initial tip state
    public static final int[] RED_CLOSE_IDS = {34, 35, 36, 37};
    public static final int[] RED_FAR_IDS = {30, 31, 32, 33};
    public static final int[] BLUE_CLOSE_IDS = {42, 43, 44, 45};
    public static final int[] BLUE_FAR_IDS = {38, 39, 40, 41};
    private final int[] FAR_IDS;
    private final int[] CLOSE_IDS;
    private final VisionPortal portal;

    public static double CAMERA_HEIGHT = -1;
    public static double ACTIVE_HEIGHT = -1;
    public static double THRESHOLD = 0.25;

    // Side tipped toward, not away
    // Assume starting position leads to tip toward far
    public enum TipStatus {
        CLOSE,
        FAR
    }
    private TipStatus tipStatus = TipStatus.FAR;

    public AprilMcTagger(HardwareMap hardwareMap, boolean isRed)
    {
        aprilTagProcessor = new AprilTagProcessor.Builder().setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();

        FAR_IDS = isRed ? RED_FAR_IDS : BLUE_FAR_IDS;
        CLOSE_IDS = isRed ? RED_CLOSE_IDS : BLUE_CLOSE_IDS;

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Camera"))
                .addProcessor(aprilTagProcessor)
                .build();
    }

    public TipStatus status() {
        return tipStatus;
    }

    private static boolean contains(int[] e, int s) {
        for (int d: e) if (d == s) return true;
        return false;
    }

    public ArrayList<AprilTagDetection> update() {
        ArrayList<AprilTagDetection> detect = aprilTagProcessor.getFreshDetections();
        if (detect != null) {
            for (AprilTagDetection d: detect) {
                AprilTagSingleDetection de = (AprilTagSingleDetection) d;
                double target = ACTIVE_HEIGHT - CAMERA_HEIGHT;
                if (d.rawPose.y < (1-THRESHOLD) * target || d.rawPose.y > (1+THRESHOLD) * target) continue;

                if (contains(FAR_IDS, de.id)) {
                    tipStatus = TipStatus.FAR;
                }
                if (contains(CLOSE_IDS, de.id)) {
                    tipStatus = TipStatus.CLOSE;
                }
            }
        }
        return detect;
    }

    public void stop() {
        portal.close();
    }
}
