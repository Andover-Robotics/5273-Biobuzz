package org.firstinspires.ftc.teamcode.subsystems.camera;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

import javax.annotation.Nullable;

@Config
public class Limelight {
    private final Limelight3A limelight;
    // Tags seen by the "closer" or "farther" of the position to the initial tip state
    public static final int[] RED_CLOSE_IDS = {34, 35, 36, 37};
    public static final int[] RED_FAR_IDS = {30, 31, 32, 33};
    public static final int[] BLUE_CLOSE_IDS = {42, 43, 44, 45};
    public static final int[] BLUE_FAR_IDS = {38, 39, 40, 41};
    private final int[] FAR_IDS;
    private final int[] CLOSE_IDS;

    public static double CENTER_MOTION = -10;
    public static double SWAP_TIME = 5.0 / 1000;
    public static int APRIL_PIPELINE = 1;
    public static int BALL_PIPELINE = 5;
    public static double ALPHA = 0.2;

    // Side tipped toward, not away
    // Assume starting position leads to tip toward far
    public enum TipStatus {
        CLOSE,
        FAR;

        TipStatus flip() {
            return this == CLOSE ? FAR : CLOSE;
        }
    }
    private TipStatus tipStatus = TipStatus.FAR;
    private double tipHeight = 0;
    private int ballCount = 0;
    private long lastTime = 0;
    private double accumTime = 0;
    private int requestedPipeline = APRIL_PIPELINE;
    private boolean isFlipped = false;
    private long lastApril = 0;
    private double lastResult = 0;
    private double velocity = 0;
    private long lastAprilSeen = 0;
    @Nullable
    private LLResultTypes.FiducialResult previousTag = null;

    public Limelight(HardwareMap map, boolean isRed) {
        limelight = map.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRIL_PIPELINE);
        limelight.start();

        FAR_IDS = isRed ? RED_FAR_IDS : BLUE_FAR_IDS;
        CLOSE_IDS = isRed ? RED_CLOSE_IDS : BLUE_CLOSE_IDS;
        lastTime = System.nanoTime();
    }

    public TipStatus status() {
        if (!isFlipped) return tipStatus;
        return tipStatus.flip();
    }

    public double getHeight() { return tipHeight; }
    public int getBallCount() { return ballCount; }

    private static boolean contains(int[] e, int s) {
        for (int d: e) if (d == s) return true;
        return false;
    }

    public void update() {
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getTimestamp() == lastResult) return;

        long now = System.nanoTime();
        double diff = (now - lastTime) / 1e9;

        lastResult = result.getTimestamp();

        int pipeline = result.getPipelineIndex();
        if (pipeline == requestedPipeline) accumTime += diff;

        if (result.isValid()) {
            if (pipeline == APRIL_PIPELINE) aprilTagDetection(result);
            else ballCountDetection(result);
        }

        if (accumTime >= SWAP_TIME) {
            int next = requestedPipeline == APRIL_PIPELINE ? BALL_PIPELINE : APRIL_PIPELINE;
            limelight.pipelineSwitch(next);
            requestedPipeline = next;
            accumTime = 0;
        }

        lastTime = now;
    }

    private void aprilTagDetection(LLResult result) {
        List<LLResultTypes.FiducialResult> r = result.getFiducialResults();
        double prevHeight = tipHeight;

        LLResultTypes.FiducialResult currentTag = null;
        LLResultTypes.FiducialResult fallbackTag = null;

        for (LLResultTypes.FiducialResult tag: r) {
            int id = tag.getFiducialId();
            if (!contains(FAR_IDS, id) && !contains(CLOSE_IDS, id)) continue;

            if (previousTag != null && id == previousTag.getFiducialId()) currentTag = tag;
            else if (fallbackTag == null) fallbackTag = tag;
        }

        if (currentTag == null) {
            currentTag = fallbackTag;
            // The previous tag is used as height baseline but this new tag has a different ID
            previousTag = null;
        }
        if (currentTag == null) return;

        int id = currentTag.getFiducialId();
        long now = System.nanoTime();
        double height = currentTag.getTargetYDegrees();

        if (contains(FAR_IDS, id)) {
            if (tipStatus != TipStatus.CLOSE) isFlipped = false;
            tipStatus = TipStatus.CLOSE;
        } else {
            if (tipStatus != TipStatus.FAR) isFlipped = false;
            tipStatus = TipStatus.FAR;
        }
        tipHeight = height;

        // Ensures there is at least one height measurement before
        if (previousTag != null) {
            double diff = (now - lastApril) / 1e9;
            double motion = (tipHeight - prevHeight) / diff;
            velocity = (1 - ALPHA) * velocity + ALPHA * motion;

            // Moving?
            if (velocity < CENTER_MOTION) {
                isFlipped = true;
            }

            lastApril = now;
        } else {
            // This occurs when fallback is used, or if no tag was detected previously
            velocity = 0;
        }

        lastAprilSeen = now;
        previousTag = currentTag;
    }

    private void ballCountDetection(LLResult result) {
        if (System.nanoTime() - lastAprilSeen > 100_000_000) return;

        List<LLResultTypes.DetectorResult> r = result.getDetectorResults();
        int count = 0;
        for (LLResultTypes.DetectorResult ball: r) {
            if (!ball.getClassName().equals("yellow_pollen")) continue;
            count++;
        }

        ballCount = count;
    }
}
