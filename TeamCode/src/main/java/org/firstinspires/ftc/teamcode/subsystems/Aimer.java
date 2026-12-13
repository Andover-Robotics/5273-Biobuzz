package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;


@Config
public class Aimer {
    //bottom left of field is (0,0) (red human player), top right (near red goal) is (144,144)
    //bottom right of field is (144,0) (blue human player), top left (near blue goal) is (0,144)
    //the bot is relocalized at the respective human player zone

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

    // Center of bot (half of total bot length) to center of rotation
    public static double centerOfRotationOffsetY = -0.9488; // in

    // Relative to center of rotation
    public static double turretOffsetY = -1.185; // in
    public static double botCenterToCenterOfRotOffset = centerOfRotationOffsetY;

    public static double turretHeight = 8.937; // inches

    public static double botWidth = 13.15;
    public static double botLength = 15.56;

    public static double latencyFlightTime = 0; // should be 0 latency should be handled by LUT ; seconds
    public static double latencyRobotPose = 0; // age of localization data; seconds
    public static int MAX_GOAL_ITERATION = 5; // maximum iterations of goal adjustment

    public static double targetHeight = 60.0; // inches
    public static double targetPoseForAimLeftX = 50.0;
    public static double targetPoseForAimLeftY = 59;

    public static double targetPoseForRpmLeftX = targetPoseForAimLeftX;
    public static double targetPoseForRpmLeftY = targetPoseForAimLeftY;

    public static Pose2d targetPoseForAimLeft = new Pose2d(targetPoseForAimLeftX,targetPoseForAimLeftY,Math.toRadians(90));
    public static Pose2d targetPoseForAimRight = new Pose2d(144- targetPoseForAimLeft.position.x,targetPoseForAimLeft.position.y, Math.toRadians(90));
    public static Pose2d targetPoseForRpmLeft = new Pose2d(targetPoseForRpmLeftX, targetPoseForRpmLeftY, Math.toRadians(90));
    public static Pose2d targetPoseForRpmRight = new Pose2d(144-targetPoseForRpmLeft.position.x, targetPoseForRpmLeft.position.y, Math.toRadians(90));

    public static double backLocalizationHeading = 90; // deg
    public static double frontLocalizationHeading = 90; // deg
    
    // For back left and right to get true vals
    // Do localize for 0, 0, 90 deg at the back corner lined up to one tile in x dir and 2 tiles forward (y dir) THE CENTER BETWENE THE FOUR TILES AROUND IT is most accurate
    // go back to corner and see the localization vals X_measured and Y_measured
    // the localization  value for X on the right side is the theoretical - (24 - X_measured)
    // the localization  value for Y n the right side is the theoretical + (48 + Y_measured)
    //
    // the localization  value for X on the left side is the theoretical + (24 + X_measured)
    // the localization  value for Y n the left side is the theoretical + (48 + Y_measured)
    //
    // ond front localization positions given these field offset values

    public static double theValOffOfTheoreticalXRightForNow = -0.144;
    public static double theValOffOfTheoreticalYRightForNow = 1.181;
    
    public static double localizationPoseBackLeftX = botWidth/2; // theoretically: botWidth / 2
    public static double localizationPoseBackLeftY = botLength/2 + centerOfRotationOffsetY; // theoretically: botLength / 2 + centerOfRotationOffsetY

    public static double localizationPoseBackRightX = 144-botWidth/2 - theValOffOfTheoreticalXRightForNow; // theoretically: 144-botWidth/2
    public static double localizationPoseBackRightY = botLength/2 + centerOfRotationOffsetY + theValOffOfTheoreticalYRightForNow; // theoretically: botLength/2 + centerOfRotationOffsetY

    public static double localizationPoseFrontLeftX = botWidth / 2; // theoretically: botWidth / 2
    public static double localizationPoseFrontLeftY = 144-botLength / 2 + centerOfRotationOffsetY; // theoretically: 144-botLength / 2 + centerOfRotationOffsetY

    public static double localizationPoseFrontRightX = 144-botWidth/2; // theoretically: 144-botWidth/2
    public static double localizationPoseFrontRightY = 144-botLength/2 + centerOfRotationOffsetY; // theoretically: 144-botLength/2 + centerOfRotationOffsetY

    public static Pose2d localizationPoseBackLeft = new Pose2d(localizationPoseBackLeftX, localizationPoseBackLeftY, Math.toRadians(backLocalizationHeading));
    public static Pose2d localizationPoseBackRight = new Pose2d(localizationPoseBackRightX, localizationPoseBackRightY, Math.toRadians(backLocalizationHeading));

    public static Pose2d localizationPoseFrontLeft = new Pose2d(localizationPoseFrontLeftX, localizationPoseFrontLeftY, Math.toRadians(frontLocalizationHeading));
    public static Pose2d localizationPoseFrontRight = new Pose2d(localizationPoseFrontRightX, localizationPoseFrontRightY, Math.toRadians(frontLocalizationHeading));

    public static double customPoseX = 0;
    public static double customPoseY = 0;
    public static double customPoseHeadingDeg = 90;

    //for rpm power
    public static Pose2d targetPoseForRpm = targetPoseForRpmLeft;
    public static Pose2d targetPoseAim = targetPoseForAimLeft;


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

    public void localize(Pose2d pose) {
        localizer.setPose(pose);
    }

    public void localizeForCustom() {
        localize(new Pose2d(customPoseX, customPoseY, Math.toRadians(customPoseHeadingDeg)));
    }

    public void localizeForBackLeft() {
        localizer.setPose(localizationPoseBackLeft); 
    }

    public void localizeForBackRight() {
        localizer.setPose(localizationPoseBackRight); 
    }

    public void localizeForFrontLeft() {
        localizer.setPose(localizationPoseFrontLeft); 
    }

    public void localizeForFrontRight() {
        localizer.setPose(localizationPoseFrontRight); 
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
     * TODO: Add functionality to compensate for hysteresis if necessary
     * Predicts the robot's pose due to latency and a 5-iteration estimations to find range and bearing
     * using time-of-flight and robot velocity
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
            if (i++ >= MAX_GOAL_ITERATION) break;

            // Shift Both targets opposite to the turret/robot velocity vector over total drift time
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


    // For ftc dash updates
    public void refreshPoses() {
        botCenterToCenterOfRotOffset = centerOfRotationOffsetY;

        targetPoseForAimLeft = new Pose2d(
                targetPoseForAimLeftX,
                targetPoseForAimLeftY,
                Math.toRadians(90)
        );
        targetPoseForAimRight = new Pose2d(
                144.0 - targetPoseForAimLeft.position.x,
                targetPoseForAimLeft.position.y,
                Math.toRadians(90)
        );

        targetPoseForRpmLeft = new Pose2d(
                targetPoseForRpmLeftX,
                targetPoseForRpmLeftY,
                Math.toRadians(90)
        );
        targetPoseForRpmRight = new Pose2d(
                144.0 - targetPoseForRpmLeft.position.x,
                targetPoseForRpmLeft.position.y,
                Math.toRadians(90)
        );

        double backRad = Math.toRadians(backLocalizationHeading);
        double frontRad = Math.toRadians(frontLocalizationHeading);
        double backY = botLength / 2.0 + botCenterToCenterOfRotOffset;
        double frontY = 144.0 - botLength / 2.0 + botCenterToCenterOfRotOffset;

        localizationPoseBackLeft = new Pose2d(botWidth / 2.0, backY, backRad);
        localizationPoseBackRight = new Pose2d(144.0 - botWidth / 2.0, backY, backRad);
        localizationPoseFrontLeft = new Pose2d(botWidth / 2.0, frontY, frontRad);
        localizationPoseFrontRight = new Pose2d(144.0 - botWidth / 2.0, frontY, frontRad);

        if (selectedGoal == Goal.LEFT) {
            targetPoseForRpm = targetPoseForRpmLeft;
            targetPoseAim = targetPoseForAimLeft;
        } else {
            targetPoseForRpm = targetPoseForRpmRight;
            targetPoseAim = targetPoseForAimRight;
        }
    }
}
