package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;

//52.1096
//113.1772

// 111.5193
// 53.5998

@Config
public class Aimer {
    //bottom left of field is (0,0), top right is (fieldSize,fieldSize)
    //bottom right of field is (fieldSize,0), top left is (0,fieldSize)

    public static double kP = 0.0367;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.0;
    public static double filter = 0.867;  // smoothing factor (1 = no filtering, 0 = very heavy smoothing)
    public static double maxIntegral = 1.0;
    public static double deadband = 1;
    private double integral = 0;
    private double lastDerivative = 0.0;
    private double lastError = 0;
    private long lastTimestamp = 0;
    private final Localizer localizer;
    private final Outtake outtake;

    public static boolean USE_FLIGHT_TIME_LUT = true;

    public static double fieldSize = 141.17; // Edge of tile to other edge of tile

    // Center of bot (half of total bot length) to center of rotation
    public static double centerOfRotationOffsetY = -0.858118; // in

    // Relative to center of rotation
    public static double turretOffsetY = -1.1848; // in
    public static double botCenterToCenterOfRotOffset = centerOfRotationOffsetY;

    public static double turretHeight = 8.937; // inches

    public static double botWidth = 12.75; // with screws: 13.15
    public static double botLength = 15.56;

    public static double latencyFlightTime = 0; // should be 0 latency should be handled by LUT ; seconds
    public static double latencyRobotPose = 0; // age of localization data; seconds
    public static int MAX_GOAL_ITERATION = 5; // maximum iterations of goal adjustment

    // Acceleration filter, 1 = no filtering, 0 is more filtering
    public static double accelerationFilter = 0.35;

    // For tuning
    public static double accelerationCompMultiplier = 1;

    public static double maxLinearAcceleration = 100.0; // in/s^2
    public static double maxAngularAcceleration = 20.0; // rad/s^2

    private double filteredAccelX = 0.0;
    private double filteredAccelY = 0.0;
    private double filteredAngularAccel = 0.0;

    private double lastRobotVelX = 0.0;
    private double lastRobotVelY = 0.0;
    private double lastRobotAngularVel = 0.0;

    private long lastVelocityTimestamp = 0;
    private boolean accelerationInitialized = false;

    public static double targetHeight = 60.0; // inches
    public static double targetPoseForAimLeftX = 54.0;
    public static double targetPoseForAimLeftY = 57.0;

    // add offsets, subtract for everything you add from targetPoseForAimLeftX distance reg tuned at: 53, 58
    public static double targetPoseForRpmLeftX = targetPoseForAimLeftX - 1;
    public static double targetPoseForRpmLeftY = targetPoseForAimLeftY + 1;

    public static Pose2d targetPoseForAimLeft = new Pose2d(targetPoseForAimLeftX,targetPoseForAimLeftY,Math.toRadians(90));
    public static Pose2d targetPoseForAimRight = new Pose2d(fieldSize - targetPoseForAimLeft.position.x,targetPoseForAimLeft.position.y, Math.toRadians(90));
    public static Pose2d targetPoseForRpmLeft = new Pose2d(targetPoseForRpmLeftX, targetPoseForRpmLeftY, Math.toRadians(90));
    public static Pose2d targetPoseForRpmRight = new Pose2d(fieldSize-targetPoseForRpmLeft.position.x, targetPoseForRpmLeft.position.y, Math.toRadians(90));



    // Whole tile edge to edge (including puzzle piece things - 24.312)
    // tile from the half cut field edge to puzzle piece thing - 23.175
    public static double localizationPoseTwoUpOneLateralLeftX = 23.175 + botWidth / 2; // 23.175 from left edge of field to one tile to the right (the inner tooth part, not to the outer)
    public static double localizationPoseTwoUpOneLateralRightX = fieldSize - localizationPoseTwoUpOneLateralLeftX;
    public static double localizationPoseTwoUpOneLateralY = 46.678 + botLength / 2 + centerOfRotationOffsetY; // 46.678 from bottom edge to two tiles up (covering the third tile's puzzle piece things)
    public static Pose2d localizationPoseTwoUpOneLateralLeft = new Pose2d(localizationPoseTwoUpOneLateralLeftX, localizationPoseTwoUpOneLateralY, Math.toRadians(90));
    public static Pose2d localizationPoseTwoUpOneLateralRight = new Pose2d(localizationPoseTwoUpOneLateralRightX, localizationPoseTwoUpOneLateralY, Math.toRadians(90));


    public static double localizationPoseCloseRightX = 133.96;
    public static double localizationPoseCloseRightY = 6.86;
    public static double localizationPoseCloseRightHeading = 90.0;

    public static double localizationPoseFarRightX = 132.7;
    public static double localizationPoseFarRightY = 133.0;
    public static double localizationPoseFarRightHeading = 90.0;

    public static double localizationPoseCloseLeftX = 6.907;
    public static double localizationPoseCloseLeftY = 7.128;
    public static double localizationPoseCloseLeftHeading = 90.0;

    public static double localizationPoseFarLeftX = 6.8;
    public static double localizationPoseFarLeftY = 134.27;
    public static double localizationPoseFarLeftHeading = 90.0;

    public static Pose2d localizationPoseCloseRight = new Pose2d(localizationPoseCloseRightX, localizationPoseCloseRightY, Math.toRadians(localizationPoseCloseRightHeading));
    public static Pose2d localizationPoseFarRight = new Pose2d(localizationPoseFarRightX, localizationPoseFarRightY, Math.toRadians(localizationPoseFarRightHeading));
    public static Pose2d localizationPoseCloseLeft = new Pose2d(localizationPoseCloseLeftX, localizationPoseCloseLeftY, Math.toRadians(localizationPoseCloseLeftHeading));
    public static Pose2d localizationPoseFarLeft = new Pose2d(localizationPoseFarLeftX, localizationPoseFarLeftY, Math.toRadians(localizationPoseFarLeftHeading));

    public static double leftAutoStartX = 7.1588;
    public static double leftAutoStartY = 38.163;
    public static double leftAutoStartHeading = -89.4392;

    public static double rightAutoStartX = 134.4;
    public static double rightAutoStartY = 54.4;
    public static double rightAutoStartHeading = 180.0;

    public static Pose2d leftAutoStartPose = new Pose2d(leftAutoStartX, leftAutoStartY, Math.toRadians(leftAutoStartHeading));
    public static Pose2d rightAutoStartPose = new Pose2d(rightAutoStartX, rightAutoStartY, Math.toRadians(rightAutoStartHeading));


    public static double customPoseX = 0;
    public static double customPoseY = 0;
    public static double customPoseHeadingDeg = 90;

    //for rpm power
    public static Pose2d targetPoseForRpm = targetPoseForRpmLeft;
    public static Pose2d targetPoseAim = targetPoseForAimLeft;

    /*
    // For Close Shooting
    //how far from the back of the field the aiming point is
    public static double goalBackAimClose = 13.0; // Only for aiming
    public static double goalBackForRpmClose = 7; // rpm depends on this // normal val: 8
    public static double goalBackAimFar = 14; // Only for aiming
    public static double goalBackForRpmFar = 10; // rpm depends on this // normal val: 8

    // For Far Shooting
    //how far from the side border of the field (where drivers stand) the aiming point is
    public static double goalOutAimClose = 20.0; //s only for aiming
    public static double goalOutForRpmClose = 10; // rpm depends on this // normal val: 15
    public static double goalOutAimFar = 10; // only for aiming
    public static double goalOutForRpmFar = 6; // rpm depends on this // normal val: 15
    */

    // Y vals are universal
    // Bounds for shoot indicator
    public static double shootIndicatorZoneCloseBoundaryLeftX = 10;
    public static double shootIndicatorZoneCloseBoundaryY = botLength/2 + turretOffsetY;

    public static double shootIndicatorZoneGoalPointLeftX = targetPoseForAimLeftX;
    public static double shootIndicatorZoneGoalPointY = targetPoseForAimLeftY;

    public static double shootIndicatorZoneFarBoundaryLeftX = 10;
    public static double shootIndicatorZoneFarBoundaryY = fieldSize - (botLength/2 + turretOffsetY);


    // Bounds for auto shoot
    public static double autoShootZoneCloseBoundaryLeftX = 10;
    public static double autoShootZoneCloseBoundaryY = 52;

    public static double autoShootZoneGoalPointLeftX = targetPoseForAimLeftX;
    public static double autoShootZoneGoalPointY = targetPoseForAimLeftY;

    public static double autoShootZoneFarBoundaryLeftX = 10;
    public static double autoShootZoneFarBoundaryY = fieldSize - autoShootZoneCloseBoundaryY;

    private boolean isFarShooting = false;

    public enum Goal {
        LEFT,
        RIGHT
    }

    public enum LocalizeCorner {
        BACKRIGHT,
        BACKLEFT,
        FRONTRIGHT,
        FRONTLEFT,
    }

    public static Goal selectedGoal = Goal.LEFT;

    public Aimer(Localizer localizer, boolean isFarShooting, Outtake outtake) {
        this.localizer = localizer;
        //defaults to red goal
        this.isFarShooting = isFarShooting;
        setRightTarget();
        this.outtake = outtake;
    }

    public void setLeftTarget() {
        selectedGoal = Goal.LEFT;

        targetPoseForRpm = targetPoseForRpmLeft;
        targetPoseAim = targetPoseForAimLeft;
    }

    public void setRightTarget(){
        selectedGoal = Goal.RIGHT;

        targetPoseForRpm = targetPoseForRpmRight;
        targetPoseAim = targetPoseForAimRight;

    }

    public Goal getGoal() {
        return selectedGoal;
    }

    public Pose2d getTurretPose() {
        Pose2d robotPose = localizer.getPose();
        double headingRadians = robotPose.heading.toDouble();
        double turretX = robotPose.position.x - (turretOffsetY * Math.sin(headingRadians));
        double turretY = robotPose.position.y + (turretOffsetY * Math.cos(headingRadians));
        return new Pose2d(turretX, turretY, headingRadians);
    }

    public void localize(Pose2d pose) {
        localizer.setPose(pose);
    }

    public void localizeForCustom() {
        localize(new Pose2d(customPoseX, customPoseY, Math.toRadians(customPoseHeadingDeg)));
    }

    public void localizeForCloseLeft() {
        localizer.setPose(localizationPoseCloseLeft);
    }

    public void localizeForCloseRight() {
        localizer.setPose(localizationPoseCloseRight);
    }

    public void localizeForFarLeft() {
        localizer.setPose(localizationPoseFarLeft);
    }

    public void localizeForFarRight() {
        localizer.setPose(localizationPoseFarRight);
    }

    public void localizeForTwoUpOneLateralLeft() {
        localizer.setPose(localizationPoseTwoUpOneLateralLeft);
    }

    public void localizeForTwoUpOneLateralRight() {
        localizer.setPose(localizationPoseTwoUpOneLateralRight);
    }

    public void setLocalizationPoseFarLeft(Pose2d pose) {
        localizationPoseFarLeft = new Pose2d(pose.position, pose.heading);
    }

    public void setLocalizationPoseCloseRight(Pose2d pose) {
        localizationPoseCloseRight = new Pose2d(pose.position, pose.heading);
    }

    public void setLocalizationPoseCloseLeft(Pose2d pose) {
        localizationPoseCloseLeft = new Pose2d(pose.position, pose.heading);
    }

    public void setLocalizationPoseFarRight(Pose2d pose) {
        localizationPoseFarRight = new Pose2d(pose.position, pose.heading);
    }

    public void setLeftAutoStartPos(Pose2d pose) {
        leftAutoStartPose = new Pose2d(pose.position, pose.heading);
    }

    public void setRightAutoStartPos(Pose2d pose) {
        rightAutoStartPose = new Pose2d(pose.position, pose.heading);
    }

    public boolean posToAimLeftGoalPose() {
        return getTurretPose().position.x < targetPoseForAimLeftX;
    }

    public boolean posToAimRightGoalPose() {
        return getTurretPose().position.x > fieldSize - targetPoseForAimLeftX;
    }

    public boolean withinAutoShootZone() {
        // zone boundary points
        double closeX, closeY;
        double goalPointX, goalPointY;
        double farX, farY;

        if (selectedGoal == Goal.LEFT) {
            closeX = autoShootZoneCloseBoundaryLeftX;
            closeY = autoShootZoneCloseBoundaryY;

            goalPointX = autoShootZoneGoalPointLeftX;
            goalPointY = autoShootZoneGoalPointY;

            farX = autoShootZoneFarBoundaryLeftX;
            farY = autoShootZoneFarBoundaryY;
        }
        else {
            closeX = fieldSize - autoShootZoneCloseBoundaryLeftX;
            closeY = autoShootZoneCloseBoundaryY;

            goalPointX = fieldSize - autoShootZoneGoalPointLeftX;
            goalPointY = autoShootZoneGoalPointY;

            farX = fieldSize - autoShootZoneFarBoundaryLeftX;
            farY = autoShootZoneFarBoundaryY;
        }

        return withinZone(closeX, closeY, goalPointX, goalPointY, farX, farY);
    }

    /* 
     * Run this furthest away from localizer.update() because its not as important to get low latency/accuracy
     * The aiming methods are important to put closest to localizer.getPose()
     *
     * This is for shootability positionally, Range wise can be another check for shootability
     *
     * Draws a ray from the goal through shootingZoneCornerClose
     * Draws another ray from the goal through shootingZoneCornerFar
     * Everything between the two rays to the field boundary is inside the shooting zone
     */
    public boolean withinShootIndicationZone() {
        // zone boundary points
        double closeX, closeY;
        double goalPointX, goalPointY;
        double farX, farY;

        if (selectedGoal == Goal.LEFT) {
            closeX = shootIndicatorZoneCloseBoundaryLeftX;
            closeY = shootIndicatorZoneCloseBoundaryY;

            goalPointX = shootIndicatorZoneGoalPointLeftX;
            goalPointY = shootIndicatorZoneGoalPointY;

            farX = shootIndicatorZoneFarBoundaryLeftX;
            farY = shootIndicatorZoneFarBoundaryY;
        }
        else {
            closeX = fieldSize - shootIndicatorZoneCloseBoundaryLeftX;
            closeY = shootIndicatorZoneCloseBoundaryY;

            goalPointX = fieldSize - shootIndicatorZoneGoalPointLeftX;
            goalPointY = shootIndicatorZoneGoalPointY;

            farX = fieldSize - shootIndicatorZoneFarBoundaryLeftX;
            farY = shootIndicatorZoneFarBoundaryY;
        }

        return withinZone(closeX, closeY, goalPointX, goalPointY, farX, farY);
    }

    public boolean withinZone(double closeX, double closeY, double goalPointX, double goalPointY, double farX, double farY) {
        Pose2d robotPose = localizer.getPose();
        double headingRadians = robotPose.heading.toDouble();

        double turretX = robotPose.position.x - (turretOffsetY * Math.sin(headingRadians));
        double turretY = robotPose.position.y + (turretOffsetY * Math.cos(headingRadians));

        if (turretX < 0 || turretX > fieldSize || turretY < 0 || turretY > fieldSize) {
            return false;
        }

        // Vectors from goal to the two corners
        double ax = closeX - goalPointX;
        double ay = closeY - goalPointY;

        double bx = farX - goalPointX;
        double by = farY - goalPointY;

        // Vector from goal to turret
        double px = turretX - goalPointX;
        double py = turretY - goalPointY;

        // Cross products
        double crossAB = ax * by - ay * bx;
        double crossAP = ax * py - ay * px;
        double crossPB = px * by - py * bx;

        // Check if point is between the two rays
        if (crossAB > 0) {
            return crossAP >= 0 && crossPB >= 0;
        } else {
            return crossAP <= 0 && crossPB <= 0;
        }
    }

    public double[] calculateLocalizedData() {
        Pose2d robotPose = localizer.getPose();
        double headingRadians = robotPose.heading.toDouble();

        double turretX = robotPose.position.x - (turretOffsetY * Math.sin(headingRadians));
        double turretY = robotPose.position.y + (turretOffsetY * Math.cos(headingRadians));

        double dxForRpm = targetPoseForRpm.position.x - turretX;
        double dyForRpm = targetPoseForRpm.position.y - turretY;

        double dxAim = targetPoseAim.position.x - turretX;
        double dyAim = targetPoseAim.position.y - turretY;

        double horizontalDistanceForRpm = Math.hypot(dxForRpm, dyForRpm);

        double dz = targetHeight - turretHeight;

        double currentHeading = robotPose.heading.toDouble();

        // point-to-point distance, only used for outtake rpm
        double range = Math.hypot(horizontalDistanceForRpm, dz);

        // only used for aim
        double desiredHeading = Math.atan2(dyAim, dxAim);

        double bearing = Math.toDegrees(desiredHeading - currentHeading);
        bearing = -angleWrapDegrees(bearing);

        return new double[]{range, bearing};
    }

    public double calculateBearing() {
        Pose2d robotPose = localizer.getPose();
        double currentHeadingRadians = robotPose.heading.toDouble();

        double turretX = robotPose.position.x - (turretOffsetY * Math.sin(currentHeadingRadians));
        double turretY = robotPose.position.y + (turretOffsetY * Math.cos(currentHeadingRadians));

        double dxAim = targetPoseAim.position.x - turretX;
        double dyAim = targetPoseAim.position.y - turretY;

        // only used for aim
        double desiredHeading = Math.atan2(dyAim, dxAim);


        double bearing = Math.toDegrees(desiredHeading - currentHeadingRadians);
        bearing = -angleWrapDegrees(bearing);

        return bearing;
    }

    public double calculateRangeGivenPose(double xPos, double yPos, double headingRadians) {
        Pose2d givenPose = new Pose2d(xPos, yPos, headingRadians);

        double turretX = givenPose.position.x - (turretOffsetY * Math.sin(headingRadians));
        double turretY = givenPose.position.y + (turretOffsetY * Math.cos(headingRadians));

        double dxForRpm = targetPoseForRpm.position.x - turretX;
        double dyForRpm = targetPoseForRpm.position.y - turretY;

        double horizontalDistanceForRpm = Math.hypot(dxForRpm, dyForRpm);

        double dz = targetHeight - turretHeight;

        // point-to-point distance
        double range = Math.hypot(horizontalDistanceForRpm, dz);

        return range;
    }

    /*
    Old bad version?

    private double angleWrapDegrees(double angle) {
        return (angle + 180) % 360 - 180;
    }*/

    private double angleWrapDegrees(double angle) {
        return ((angle % 360.0) + 540.0) % 360.0 - 180.0;
    }

    public double calculateTurnPowerFromBearing(double bearing) {
        // If apriltag lost - reset PID state and return no correction
        if (Double.isNaN(bearing)) {
            integral = 0;
            lastError = 0;
            lastDerivative = 0;
            lastTimestamp = 0;
            return 0.0;
        }

        double error = angleWrapDegrees(bearing);
        if (Math.abs(error) < deadband) {
            integral = 0;
            lastError = error;
            lastDerivative = 0;
            return 0;
        }

        // Time diff in seconds
        long currentTime = System.currentTimeMillis();
        double deltaTime;

        if (lastTimestamp == 0) {
            deltaTime = 0.01;  // assume 10 ms on first loop
        } else {
            deltaTime = (currentTime - lastTimestamp) / 1000.0;
        }
        lastTimestamp = currentTime;

        // Don't consider > 100 ms or < 5ms
        deltaTime = Math.max(Math.min(deltaTime, 0.1), .005);

        // Integral accumulation
        integral += error * deltaTime;
        integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));

        // Derivative with smoothing
        double rawDerivative = (error - lastError) / deltaTime;
        double derivative = (1 - filter) * lastDerivative + filter * rawDerivative;
        lastDerivative = derivative;
        lastError = error;

        // Gets proper direction
        double feedforward = Math.signum(error) * kF;

        // output
        double power = kP * error + kI * integral + kD * derivative + feedforward;

        return Math.max(-1, Math.min(1, power));
    }


    /*
     * TODO: Add functionality to compensate for hysteresis if necessary, latency comp may be enough
     * Predicts the robot's pose due to latency and a 5-iteration estimations to find range and bearing
     *
     * 1. target position - the turret velocity * flight time
     * 2. Using new target, recalculate distance and flight time
     * 3. repeat
     *
     * robotVels are field centric
     * robotVel: in/sec; robotVelAngular : rad/sec;
     */
    public double[] calculateLocalizedDataVelocityComp(double robotVelX, double robotVelY, double robotVelAngular) {
        Pose2d robotPose = localizer.getPose();

        // Compensate for latency by projecting robot pose forward
        double predictedX = robotPose.position.x + (robotVelX * latencyRobotPose);
        double predictedY = robotPose.position.y + (robotVelY * latencyRobotPose);
        double currentHeading = robotPose.heading.toDouble();
        double predictedHeading = currentHeading + (robotVelAngular * latencyRobotPose);

        // turret offset relative
        double turretOffsetXField = -turretOffsetY * Math.sin(predictedHeading);
        double turretOffsetYField = turretOffsetY * Math.cos(predictedHeading);

        double turretX = predictedX + turretOffsetXField;
        double turretY = predictedY + turretOffsetYField;

        double tanVx = -robotVelAngular * turretOffsetYField;
        double tanVy = robotVelAngular * turretOffsetXField;

        double turretBaseVelX = robotVelX + tanVx;
        double turretBaseVelY = robotVelY + tanVy;

        // Iterative Virtual Goal Convergence Loop
        double virtualTargetAimX = targetPoseAim.position.x;
        double virtualTargetAimY = targetPoseAim.position.y;
        double virtualTargetRpmX = targetPoseForRpm.position.x;
        double virtualTargetRpmY = targetPoseForRpm.position.y;

        int i = 0;
        double range = 0.0;
        double finalTimeOfFlight = 0.0;

        while (true) {
            // Calculate range dynamically using the current iterative virtual RPM target
            double dxRpm = virtualTargetRpmX - turretX;
            double dyRpm = virtualTargetRpmY - turretY;

            double horizontalDistanceForRpm = Math.hypot(dxRpm, dyRpm);
            double dz = targetHeight - turretHeight;

            range = Math.hypot(horizontalDistanceForRpm, dz);

            double timeOfFlight = 0;
            if (USE_FLIGHT_TIME_LUT) {
                double targetRpm = outtake.getRegressionRPM(range);
                timeOfFlight = outtake.linearInterpolationFlightTime(targetRpm);
            }

            if (timeOfFlight <= 0.0) {
                break;
            }

            finalTimeOfFlight = latencyFlightTime + timeOfFlight;

            // Last goal iteration needs to keep time and range accurate
            if (i >= MAX_GOAL_ITERATION) break;

            i++;

            // Compensate both target positions for turret displacement
            virtualTargetAimX = targetPoseAim.position.x - (turretBaseVelX * finalTimeOfFlight);
            virtualTargetAimY = targetPoseAim.position.y - (turretBaseVelY * finalTimeOfFlight);

            virtualTargetRpmX = targetPoseForRpm.position.x - (turretBaseVelX * finalTimeOfFlight);
            virtualTargetRpmY = targetPoseForRpm.position.y - (turretBaseVelY * finalTimeOfFlight);
        }

        // Final Distance and Heading Calculations using the above
        double dxAim = virtualTargetAimX - turretX;
        double dyAim = virtualTargetAimY - turretY;

        // range is already finalized from the last iteration of the loop above
        double desiredHeading = Math.atan2(dyAim, dxAim);

        double bearing = Math.toDegrees(desiredHeading - predictedHeading);
        bearing = -angleWrapDegrees(bearing);

        //double turnPower = -calculateTurnPowerFromBearing(bearing);
        return new double[]{range, bearing};
        //return new double[]{turnPower, range, bearing, Math.toDegrees(desiredHeading)};
    }

    public double[] calculateLocalizedDataVelocityAndAccelComp(double robotVelX, double robotVelY, double robotVelAngular) {
        double[] acceleration = {0, 0, 0};

        Pose2d robotPose = localizer.getPose();
        acceleration = estimateAcceleration( robotVelX, robotVelY, robotVelAngular);

        double robotAccelX = acceleration[0];
        double robotAccelY = acceleration[1];
        double robotAngularAccel = acceleration[2];

        // Latency compensation
        double latency = latencyRobotPose;

        double currentHeading = robotPose.heading.toDouble();

        double predictedX = robotPose.position.x + robotVelX * latency + 0.5 * robotAccelX * latency * latency;

        double predictedY = robotPose.position.y + robotVelY * latency + 0.5 * robotAccelY * latency * latency;

        double predictedHeading = currentHeading + robotVelAngular * latency + 0.5 * robotAngularAccel * latency * latency;

        // Predict velocities at end of localization latency
        double predictedVelX = robotVelX + robotAccelX * latency;
        double predictedVelY = robotVelY + robotAccelY * latency;

        double predictedAngularVel = robotVelAngular + robotAngularAccel * latency;

        // Calculate turret pos
        double turretOffsetXField = -turretOffsetY * Math.sin(predictedHeading);

        double turretOffsetYField = turretOffsetY * Math.cos(predictedHeading);

        double turretX = predictedX + turretOffsetXField;
        double turretY = predictedY + turretOffsetYField;

        // Turret Vel
        double tangentialVelX = -predictedAngularVel * turretOffsetYField;

        double tangentialVelY = predictedAngularVel * turretOffsetXField;

        double turretVelX = predictedVelX + tangentialVelX;
        double turretVelY = predictedVelY + tangentialVelY;

        // Turret accel

        // Tangential acceleration
        double tangentialAccelX = -robotAngularAccel * turretOffsetYField;

        double tangentialAccelY = robotAngularAccel * turretOffsetXField;

        // Centripetal acceleration
        double centripetalAccelX = -predictedAngularVel * predictedAngularVel * turretOffsetXField;

        double centripetalAccelY = -predictedAngularVel * predictedAngularVel * turretOffsetYField;

        double turretAccelX = robotAccelX + tangentialAccelX + centripetalAccelX;

        double turretAccelY = robotAccelY + tangentialAccelY + centripetalAccelY;

        double virtualTargetAimX = targetPoseAim.position.x;
        double virtualTargetAimY = targetPoseAim.position.y;

        double virtualTargetRpmX = targetPoseForRpm.position.x;
        double virtualTargetRpmY = targetPoseForRpm.position.y;

        int i = 0;

        double range = 0.0;
        double finalTimeOfFlight = 0.0;

        while (true) {

            // Calculate current virtual RPM range
            double dxRpm = virtualTargetRpmX - turretX;
            double dyRpm = virtualTargetRpmY - turretY;

            double horizontalDistanceForRpm =
                    Math.hypot(dxRpm, dyRpm);

            double dz = targetHeight - turretHeight;

            range = Math.hypot(horizontalDistanceForRpm, dz);

            // Calculate projectile flight time
            double timeOfFlight = 0.0;

            if (USE_FLIGHT_TIME_LUT) {
                double targetRpm = outtake.getRegressionRPM(range);

                timeOfFlight =
                        outtake.linearInterpolationFlightTime(targetRpm);
            }

            if (timeOfFlight <= 0.0) {
                break;
            }

            finalTimeOfFlight = latencyFlightTime + timeOfFlight;

            // Stop after maximum iterations
            if (i >= MAX_GOAL_ITERATION) {
                break;
            }

            i++;

            // Velocity and Acceleration Compensation
            double t = finalTimeOfFlight;
            double tSquared = t * t;

            // Total turret displacement during projectile flight
            double displacementX = turretVelX * t + 0.5 * turretAccelX * tSquared * accelerationCompMultiplier;

            double displacementY = turretVelY * t + 0.5 * turretAccelY * tSquared * accelerationCompMultiplier;

            // Shift both virtual targets opposite to turret movement
            virtualTargetAimX = targetPoseAim.position.x - displacementX;

            virtualTargetAimY = targetPoseAim.position.y - displacementY;

            virtualTargetRpmX = targetPoseForRpm.position.x - displacementX;

            virtualTargetRpmY = targetPoseForRpm.position.y - displacementY;
        }

        //Bearing calcs
        double dxAim = virtualTargetAimX - turretX;
        double dyAim = virtualTargetAimY - turretY;

        double desiredHeading = Math.atan2(dyAim, dxAim);

        double bearing = Math.toDegrees(desiredHeading - predictedHeading);

        bearing = -angleWrapDegrees(bearing);

        return new double[]{range, bearing};
    }

    public double[] calculateAllLocalizedData() {
        Pose2d robotPose = localizer.getPose();
        double headingRadians = robotPose.heading.toDouble();

        double turretX = robotPose.position.x - (turretOffsetY * Math.sin(headingRadians));
        double turretY = robotPose.position.y + (turretOffsetY * Math.cos(headingRadians));

        double dxForRpm = targetPoseForRpm.position.x - turretX;
        double dyForRpm = targetPoseForRpm.position.y - turretY;

        double dxAim = targetPoseAim.position.x - turretX;
        double dyAim = targetPoseAim.position.y - turretY;

        double horizontalDistanceForRpm = Math.hypot(dxForRpm, dyForRpm);

        double dz = targetHeight - turretHeight;

        double currentHeading = robotPose.heading.toDouble();

        // point-to-point distance, only used for outtake rpm
        double range = Math.hypot(horizontalDistanceForRpm, dz);

        // only used for aim
        double desiredHeading = Math.atan2(dyAim, dxAim);


        double bearing = Math.toDegrees(desiredHeading - currentHeading);
        bearing = -angleWrapDegrees(bearing);

        double turnPower = -calculateTurnPowerFromBearing(bearing);
        return new double[]{turnPower, range, bearing, Math.toDegrees(desiredHeading)};
    }

    private double[] estimateAcceleration(double robotVelX, double robotVelY, double robotVelAngular) {
        long currentTime = System.currentTimeMillis();

        if (lastVelocityTimestamp == 0) {
            lastVelocityTimestamp = currentTime;

            lastRobotVelX = robotVelX;
            lastRobotVelY = robotVelY;
            lastRobotAngularVel = robotVelAngular;

            return new double[]{0, 0, 0};
        }

        double dt = (currentTime - lastVelocityTimestamp) / 1000.0;

        lastVelocityTimestamp = currentTime;

        if (dt > 0.1) {
            resetAccelerationEstimator();
            return new double[]{0, 0, 0};
        }

        if (dt < 0.005) {
            lastRobotVelX = robotVelX;
            lastRobotVelY = robotVelY;
            lastRobotAngularVel = robotVelAngular;

            return new double[]{filteredAccelX, filteredAccelY, filteredAngularAccel};
        }

        double rawAccelX = (robotVelX - lastRobotVelX) / dt;
        double rawAccelY = (robotVelY - lastRobotVelY) / dt;

        double rawAngularAccel = (robotVelAngular - lastRobotAngularVel) / dt;

        lastRobotVelX = robotVelX;
        lastRobotVelY = robotVelY;
        lastRobotAngularVel = robotVelAngular;

        // Filter acceleration
        if (!accelerationInitialized) {
            filteredAccelX = rawAccelX;
            filteredAccelY = rawAccelY;
            filteredAngularAccel = rawAngularAccel;

            accelerationInitialized = true;
        } else {
            filteredAccelX = (1 - accelerationFilter) * filteredAccelX + accelerationFilter * rawAccelX;
            filteredAccelY = (1 - accelerationFilter) * filteredAccelY + accelerationFilter * rawAccelY;

            filteredAngularAccel = (1 - accelerationFilter) * filteredAngularAccel + accelerationFilter * rawAngularAccel;
        }

        // Limit linear acceleration magnitude
        double accelerationMagnitude = Math.hypot(filteredAccelX, filteredAccelY);

        if (accelerationMagnitude > maxLinearAcceleration) {
            double scale = maxLinearAcceleration / accelerationMagnitude;

            filteredAccelX *= scale;
            filteredAccelY *= scale;
        }

        // Limit angular acceleration
        filteredAngularAccel = Math.max( -maxAngularAcceleration, Math.min(maxAngularAcceleration, filteredAngularAccel));

        return new double[]{
                filteredAccelX,
                filteredAccelY,
                filteredAngularAccel
        };
    }

    // Static variables could linger, so may be beneficial to call when initializing a new opmode 
    public void resetAccelerationEstimator() {
        lastVelocityTimestamp = 0;

        lastRobotVelX = 0;
        lastRobotVelY = 0;
        lastRobotAngularVel = 0;

        filteredAccelX = 0;
        filteredAccelY = 0;
        filteredAngularAccel = 0;

        accelerationInitialized = false;
    }

    // For ftc dash updates
    public void refreshPoses() {
        botCenterToCenterOfRotOffset = centerOfRotationOffsetY;

        targetPoseForAimLeft = new Pose2d(
                targetPoseForAimLeftX,
                targetPoseForAimLeftY,
                Math.toRadians(90)
        );
        targetPoseForAimRight = new Pose2d(
                fieldSize - targetPoseForAimLeftX,
                targetPoseForAimLeftY,
                Math.toRadians(90)
        );

        targetPoseForRpmLeft = new Pose2d(
                targetPoseForRpmLeftX,
                targetPoseForRpmLeftY,
                Math.toRadians(90)
        );
        targetPoseForRpmRight = new Pose2d(
                fieldSize - targetPoseForRpmLeftX,
                targetPoseForRpmLeftY,
                Math.toRadians(90)
        );

        localizationPoseCloseRight = new Pose2d(localizationPoseCloseRightX, localizationPoseCloseRightY, Math.toRadians(localizationPoseCloseRightHeading));
        localizationPoseFarLeft = new Pose2d(localizationPoseFarLeftX, localizationPoseFarLeftY, Math.toRadians(localizationPoseFarLeftHeading));

        localizationPoseCloseLeft = new Pose2d(localizationPoseCloseLeftX, localizationPoseCloseLeftY, Math.toRadians(localizationPoseCloseLeftHeading));
        localizationPoseFarRight = new Pose2d(localizationPoseFarRightX, localizationPoseFarRightY, Math.toRadians(localizationPoseFarRightHeading));

        if (selectedGoal == Goal.LEFT) {
            targetPoseForRpm = targetPoseForRpmLeft;
            targetPoseAim = targetPoseForAimLeft;
        } else {
            targetPoseForRpm = targetPoseForRpmRight;
            targetPoseAim = targetPoseForAimRight;
        }
    }
}
