package org.firstinspires.ftc.teamcode.subsystems.Camera;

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


public class AprilMcTagger {
    public VisionPortal visionPortal;
    public AprilTagProcessor aprilTagProcessor;
    public HardwareMap hardwareMap;
    public static final int[] RED_ALLIANCE_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static final int[] BLUE_ALLIANCE_IDS = {38, 39, 40, 41, 42, 43, 44, 45};
    public static int[] ALLIANCE_IDS;
    public static final int CAMERA_HEIGHT = -1;
    public static final int ACTIVE_HEIGHT = -1;

    public AprilMcTagger(HardwareMap hardwareMap,boolean isRed)
    {
        aprilTagProcessor = new AprilTagProcessor.Builder().setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        AprilTagGameDatabase.getBioBuzzTagLibrary();

        this.hardwareMap = hardwareMap;
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Camera"))
                .addProcessor(aprilTagProcessor)
                .build();

    }
    private boolean contains(int[] arr, int n)
    {
        for(int i: arr)
            if(i == n) return true;
        return false;
    }
    private void setAllianceIds (boolean b)
    {
        if(b) ALLIANCE_IDS = RED_ALLIANCE_IDS;
        else ALLIANCE_IDS = BLUE_ALLIANCE_IDS;
    }
    public ArrayList<AprilTagDetection> getDetections()
    {
        //rawpose.y for height

        return aprilTagProcessor.getDetections();
    }
    public boolean isTippedFresh()
    {
        //
       List<AprilTagDetection> detections =  aprilTagProcessor.getFreshDetections();
       for(AprilTagDetection detection: detections)
       {
           if(contains(ALLIANCE_IDS, ((AprilTagSingleDetection)detection).id)) continue;
           if(detection.rawPose.y >= (ACTIVE_HEIGHT - CAMERA_HEIGHT) * .75 && detection.rawPose.y <= (ACTIVE_HEIGHT - CAMERA_HEIGHT) * 1.25) return true;
           //detection.rawPose.y with some threshold
       }
       return false;
    }
    // might remove these 2 later
    public boolean isTippedRotten()
    {
        return false;
    }
    public boolean isTipped()
    {
        return false;
    }



}
