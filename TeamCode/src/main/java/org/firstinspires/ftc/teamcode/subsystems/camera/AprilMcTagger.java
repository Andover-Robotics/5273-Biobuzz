package org.firstinspires.ftc.teamcode.subsystems.camera;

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
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;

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

    // Angle of camera facing up (which is opposite of facing down for BallDetection)
    // Is camera going to be rotated around Z?
    public static double CAMERA_ANGLE = Math.toRadians(0);
    public static Position CAMERA_POSITION = new Position(DistanceUnit.INCH, 0, 0, 0, 0);
    // Camera height
    public static double CAMERA_HEIGHT = -1;
    public static double THRESHOLD = 0.25;
    public static long DROPOUT = 100 * 1_000_000;

    // Side tipped toward, not away
    // Assume starting position leads to tip toward far
    public enum TipStatus {
        CLOSE,
        FAR
    }
    private TipStatus tipStatus = TipStatus.FAR;
    private double tipHeight = 0;
    private Pose3D pos = new Pose3D(new Position(), new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0));

    public AprilMcTagger(HardwareMap hardwareMap, boolean isRed)
    {
        aprilTagProcessor = new AprilTagProcessor.Builder().setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setCameraPose(CAMERA_POSITION, new YawPitchRollAngles(AngleUnit.RADIANS, 0, -CAMERA_ANGLE, 0, 0))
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

    public double getHeight() { return tipHeight; }

    public Pose2d robotLocalization() {
        return new Pose2d(
                // Origin is at center of field, so need to move that
                pos.getPosition().x + Aimer.fieldSize / 2,
                pos.getPosition().y + Aimer.fieldSize / 2,
                // Negate to increase positive to the left, then 90 to make forward 90 instead of 0
                // Should be fine to have 270 -> -90 at the bottom?
                -pos.getOrientation().getYaw(AngleUnit.RADIANS) + Math.toRadians(90)
        );
    }

    private static boolean contains(int[] e, int s) {
        for (int d: e) if (d == s) return true;
        return false;
    }

    public ArrayList<AprilTagDetection> update() {
        ArrayList<AprilTagDetection> detect = aprilTagProcessor.getFreshDetections();
        long now = System.nanoTime();
        if (detect != null) {
            for (AprilTagDetection d: detect) {
                // This method should be called every tick so this case never occurs, but be sure
                if (now - d.frameAcquisitionNanoTime > DROPOUT) continue;

                AprilTagSingleDetection de = (AprilTagSingleDetection) d;
                double height = de.ftcPose.z * Math.cos(CAMERA_ANGLE) - de.ftcPose.y * Math.sin(CAMERA_ANGLE);
                double target = height - CAMERA_HEIGHT;
                if (d.rawPose.y < (1-THRESHOLD) * target || d.rawPose.y > (1+THRESHOLD) * target) continue;

                if (contains(FAR_IDS, de.id)) {
                    tipStatus = TipStatus.FAR;
                    tipHeight = height;
                }
                if (contains(CLOSE_IDS, de.id)) {
                    tipStatus = TipStatus.CLOSE;
                    tipHeight = height;
                }

                pos = d.robotPose;
            }
        }
        return detect;
    }

    public void stop() {
        portal.close();
    }
}
