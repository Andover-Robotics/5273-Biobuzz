package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Movement;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Storage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Utils.BotVoltage;

@Config
public class BotPeriodics {
    protected final BotVoltage botVoltage;
    protected final Intake intake;
    protected final Outtake outtake;
    protected final Movement movement;
    protected final Aimer aimer;
    protected final Localizer localizer;
    protected final Storage storage;
    protected final Turret turret;
    protected final GamepadEx g1;
    protected final GamepadEx g2;
    protected final Telemetry telemetry;
    protected double bearingTurnCorrection = 0; // newest tick value (use over turnCorrection)
    private double bearingAvoidCorrection = 0;
    public static double BEARING_AVOID_IN_DEGREES = 0.0;
    protected ActionHost actionHost;
    // camera vision

    public static boolean toggleFlowerIntake = false;
    public static boolean fieldCentric = false;
    public static boolean drivetrainAim = false;
    protected boolean aimlock = true;
    public static boolean useMecanumAvoid = false;
    public static boolean constantAimlock = true;
    protected boolean mecanumAvoiding = false;
    private double servoOffset;
    protected double lastTurnCorrection = 0.0;
    protected double turnCorrection = 0.0;

    public static Aimer.Goal goal;

    protected double[] targetData = {0,0};

    public static boolean useVelComp = false;

    public static boolean continuousIntake = false;
    public static boolean manualTurretAim = false;
    private double manualTurretTarget = 0;
    public static double turretlLeftStickMult = 5.0;
    public static double turretRightStickMult = 2.0;

    public static double targetRPM = 3000;
    public static double outtakeEjectRpm = 670;
    protected static final long AIM_UPDATE_INTERVAL_MS = 0;
    protected boolean initialBackwardsTransfer = false;

    protected boolean twoMovementMode;
    protected boolean isFarShooting = false;

    protected boolean rumbledAlready = false;
    protected boolean currentlyCheckingForFullStorage = false;
    protected boolean useCurrentSensingForAimlock = true;
    public static boolean useCoordinateBasedGoalSelector = true;
    public static boolean useConstantOuttake = true;

    protected boolean manuallySelectLeft = false;
    protected boolean manuallySelectRight = false;

    public double multThing;
    private double lastTick = 0;
    private long now; // currenttime

    public BotPeriodics(HardwareMap hardwareMap, Telemetry tele, Localizer localizer, Gamepad gamepad1, Gamepad gamepad2, boolean useMovement, boolean isFarShooting) {
        this.isFarShooting = isFarShooting;
        botVoltage = new BotVoltage(hardwareMap);
        intake = new Intake(hardwareMap, botVoltage);
        outtake = new Outtake(hardwareMap, botVoltage, Outtake.Mode.RPM);
        this.localizer = localizer;
        storage = new Storage(hardwareMap, intake, botVoltage);
        turret = new Turret(hardwareMap);
        movement = new Movement(hardwareMap, localizer);
        aimer = new Aimer(localizer, isFarShooting, outtake);
        g1 = new GamepadEx(gamepad1);
        g2 = new GamepadEx(gamepad2);
        actionHost = new ActionHost();
        telemetry = tele;
        twoMovementMode = useMovement;
        servoOffset = turret.getServoOffset();

        multThing = outtake.MULTIPLIER_FOR_BAD_REGRESSION;
    }

    protected void handlePeriodics()
    {
        g1.readButtons();
        g2.readButtons();

        // Actions don't interrupt these
        botVoltage.readVoltage();
        outtake.periodic();
        actionHost.update();
        localizer.update();

        now = System.currentTimeMillis();

        /* // Required for mecanumaim, not used for loop times
        if (now - lastTick >= AIM_UPDATE_INTERVAL_MS) {
            targetData = aimer.calculateAllLocalizedData();
            lastTurnCorrection = targetData[0];
            targetRPM = outtake.getRegressionRPM(targetData[1]);
            bearingTurnCorrection = targetData[2];
        }
        turnCorrection = lastTurnCorrection;
         */

        //if (now - lastAimUpdate >= AIM_UPDATE_INTERVAL_MS) {
        //lastAimUpdate = now;

        double fieldVelocityX;
        double fieldVelocityY;
        double fieldVelocityHeading;
        if (useVelComp) {
            Vector2d velocityVector = ((PinpointLocalizer) localizer).getFieldCentricVelocity();
            fieldVelocityX = velocityVector.x;
            fieldVelocityY = velocityVector.y;
            fieldVelocityHeading = ((PinpointLocalizer) localizer).getAngularVelocity();

            targetData = aimer.calculateLocalizedDataVelocityComp(fieldVelocityX, fieldVelocityY, fieldVelocityHeading);
            targetRPM = outtake.getRegressionRPM(targetData[0]);
            bearingTurnCorrection = targetData[1];
        }
        else {
            targetData = aimer.calculateLocalizedData();
            targetRPM = outtake.getRegressionRPM(targetData[0]);
            bearingTurnCorrection = targetData[1];
        }

        //}

        handleMovementAndTurret();

        // Actions interrupt these
        if (!actionHost.isActionOneRunning()) {
            handleAimLock();
            handleOuttake();
            handleGoalSelection();
        }

        if (!actionHost.isActionOneRunning() && !actionHost.isActionTwoRunning()) {
            handleIntakeAndStorage();
        }
        else {
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        }

        handleTelemetry();

        if (g2.wasJustPressed(GamepadKeys.Button.RIGHT_STICK_BUTTON)) {
            useCurrentSensingForAimlock = true;
        }
        else if (g2.wasJustPressed(GamepadKeys.Button.LEFT_STICK_BUTTON)) {
            useCurrentSensingForAimlock = false;
        }

        if (manualTurretAim) {
            handleManualTurret();
        }
    }

    // TODO: implement if rumbledAlready, no intaking (maybe run intake slow for a bit) when voltage sensing becomes consistent
    private void handleIntakeAndStorage() {
        double g1IntakeTrigger = g1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER);
        double g2IntakeTrigger = g2.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER);
        //double ejectTrigger = g1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER);

        if (initialBackwardsTransfer) {
            storage.runTransferBackwards();
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        } else if (g1IntakeTrigger > TeleopConstants.Gamepad.TRIGGER_DEADZONE || g2IntakeTrigger > TeleopConstants.Gamepad.TRIGGER_DEADZONE) {
            intake.run();
            storage.runTransfer();

            // Only update current when intaking
            currentlyCheckingForFullStorage = true;
            storage.updateForIfFull();
        } else if (g1.getButton(GamepadKeys.Button.Y)) {
            storage.runTransferBackwards();
            intake.runBackwards();
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        } /*else if (ejectTrigger > TeleopConstants.Gamepad.TRIGGER_DEADZONE) {
            intake.runBackwards(); // only run intake backwards to eject only 5th ball
            storage.stopTransfer();
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        } */else if (continuousIntake) {
            intake.runSlow();
            storage.stopTransfer();
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        } else {
            intake.stop();
            storage.stopTransfer();
            currentlyCheckingForFullStorage = false;
            storage.stopCurrentSensing();
        }

        if (g1.wasJustPressed(GamepadKeys.Button.RIGHT_STICK_BUTTON)) {
            toggleFlowerIntake = !toggleFlowerIntake;
            if (toggleFlowerIntake)
                intake.setFlowerIntakeDown();
            else
                intake.setFlowerIntakeUp();
        }

        if (g1.getButton(GamepadKeys.Button.Y)/*|| ejectTrigger > TeleopConstants.Gamepad.TRIGGER_DEADZONE*/) {
            setRumbledAlready(false);
        }
    }

    private void handleOuttake() {
        double rightTrigger = g2.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER);

        if (useConstantOuttake) {
            outtake.set(getTargetRPM());
        }
        /*else if (g2.getButton(GamepadKeys.Button.B))
            outtake.set(outtakeEjectRpm);*/
        else {
            if (rightTrigger > TeleopConstants.Gamepad.TRIGGER_DEADZONE)
                outtake.set(getTargetRPM());
            else {
                outtake.stop();
            }
        }
    }

    private void handleManualTurret() {
        double lx = g2.getLeftX();
        double rx = g2.getRightX();

        if (Math.abs(lx) >= 0.1) {
            manualTurretTarget = wrapAngle360(manualTurretTarget + lx * turretlLeftStickMult);
        }
        if (Math.abs(rx) >= 0.01) {
//            manualTurretTarget = wrapAngle360(manualTurretTarget + rx * turretRightStickMult);
        }

        double servoPosition = manualTurretTarget * turret.getActualRangeOfMotion() / Turret.gearRatio; // deadzone is representative of the actual angle
        turret.setServos(servoPosition);
    }

    // Periodic Handlers
    protected void handleTelemetry()
    {
        /*
        telemetry.addData("Field Centric", fieldCentric);
        telemetry.addData("Outtake RPM", outtake.getMeasuredRPM());
        telemetry.addData("Target RMP", outtake.getTargetRPM());
        telemetry.addData("Bot Range", targetData[1]);
        telemetry.addData("x", localizer.getPose().position.x);
        telemetry.addData("y", localizer.getPose().position.y);

        telemetry.addData("Turn Correction:", turnCorrection);
        telemetry.addData("Manual Turret Angle", manualTurretTarget);
        telemetry.addData("Intake power: ", intake.getPower());
        telemetry.addData("Last Turn Correction", lastTurnCorrection);
        telemetry.addData("Last Turn Correction", lastTurnCorrection);
        telemetry.addData("Transfer Current", storage.getTransferCurrent());
        telemetry.addData("Intake Current", storage.getIntakeCurrent());
        telemetry.addData("Total Current", storage.getCurrent());
         */

        // /*
        telemetry.addData("Loop time: ", now - lastTick);
        lastTick = now;
        telemetry.update();
        // */

    }

    protected void handleGoalSelection() {
        if (g1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)/* || g2.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)*/) {
            manuallySelectRight = false;
            manuallySelectLeft = true;
            aimer.setLeftTarget();
            goal = Aimer.Goal.LEFT;
        }
        if (g1.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)/* || g2.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)*/) {
            manuallySelectRight = true;
            manuallySelectLeft = false;
            aimer.setRightTarget();
            goal = Aimer.Goal.RIGHT;
        }

        if (useCoordinateBasedGoalSelector) {
            if (!manuallySelectRight && aimer.posToAimLeftGoalPose()) {
                // Anytime you cross the half your manual selection goes back to automatic
                manuallySelectLeft = false;
                manuallySelectRight = false;
                aimer.setLeftTarget();
                // could do if constant aimlock, but likely unnecessary
                aimlock = true;
                goal = Aimer.Goal.LEFT;
            }
            else if (!manuallySelectLeft && aimer.posToAimRightGoalPose()) {
                manuallySelectLeft = false;
                manuallySelectRight = false;
                aimer.setRightTarget();
                aimlock = true;
                goal = Aimer.Goal.RIGHT;
            }
            else if (!manuallySelectLeft && !manuallySelectRight){
                aimlock = false;
            }
        }
    }

    protected void handleMovementAndTurret() {
        double lx = g1.getLeftX();
        double ly = g1.getLeftY();
        double rx = g1.getRightX();

        /*
        if (g1.wasJustPressed(GamepadKeys.Button.LEFT_STICK_BUTTON) || g2.wasJustPressed(GamepadKeys.Button.LEFT_STICK_BUTTON)) {
            movement.setSlow(true);
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.RIGHT_STICK_BUTTON) || g2.wasJustPressed(GamepadKeys.Button.RIGHT_STICK_BUTTON)) {
            movement.setSlow(false);
        }
        */

        if (aimlock) {
            //drivetrain control
            if (drivetrainAim) {
                if (fieldCentric) {
                    movement.teleopTickFieldCentric(
                            lx,
                            ly,
                            rx,
                            turnCorrection,
                            false
                    );
                } else {
                    movement.teleopTick(
                            lx,
                            ly,
                            rx,
                            turnCorrection
                    );
                }
            } else {
                if (useMecanumAvoid && mecanumAvoiding) {
                    // Avoiding the heading where servo must wraparound, to disable set BEARING_AVOID_IN_DEGREES = 0
                    double targetAngle = wrapAngle360(-bearingTurnCorrection + 180 + turret.getServoOffset());

                    // The center of the deadzone
                    double deadZoneHalfway = turret.getActualRangeOfMotion() + ((360.0 - turret.getActualRangeOfMotion()) / 2.0);
                    if (targetAngle > turret.getActualRangeOfMotion()) {
                        if (targetAngle < deadZoneHalfway)
                            targetAngle = turret.getActualRangeOfMotion();
                        else
                            targetAngle = 0.0;
                    }

                    double currentServoTargetPos = targetAngle / turret.getActualRangeOfMotion();

                    // 0 to 1, or 0 to servo physical range of motion
                    double lowerLimit = BEARING_AVOID_IN_DEGREES / turret.getActualRangeOfMotion();
                    double upperLimit = 1.0 - BEARING_AVOID_IN_DEGREES / turret.getActualRangeOfMotion();

                    if (currentServoTargetPos >= upperLimit) {
                        // Move counterclockwise for degrees past limit
                        double degreesPastLimit = (currentServoTargetPos - upperLimit) * 360;
                        bearingAvoidCorrection = aimer.calculateTurnPowerFromBearing(degreesPastLimit);
                    } else if (currentServoTargetPos <= lowerLimit) {
                        // Move clockwise for degrees past limit
                        double degreesPastLimit = (lowerLimit - currentServoTargetPos) * 360;
                        bearingAvoidCorrection = aimer.calculateTurnPowerFromBearing(-degreesPastLimit);
                    } else {
                        bearingAvoidCorrection = 0;
                    }
                }
                else {
                    bearingAvoidCorrection = 0;
                }

                // turret control
                if (fieldCentric) {
                    movement.teleopTickFieldCentric(
                            lx,
                            ly,
                            rx,
                            bearingAvoidCorrection,
                            false
                    );
                } else {
                    movement.teleopTick(
                            lx,
                            ly,
                            rx,
                            bearingAvoidCorrection
                    );
                }

                if (!manualTurretAim)
                    turret.rotate(bearingTurnCorrection);
            }
        }
        else {
            // No lock in
            if (fieldCentric) {
                movement.teleopTickFieldCentric(
                        lx,
                        ly,
                        rx,
                        0,
                        false
                );
            } else {
                movement.teleopTick(
                        lx,
                        ly,
                        rx,
                        0
                );
            }
        }
    }

    protected void handleAimLock() {
        Pose2d currentPose = localizer.getPose();

        /*
        if (g2.wasJustPressed(GamepadKeys.Button.X)) {
            Aimer.targetPoseForAimLeftY -= 1;
            Aimer.targetPoseForRpmLeftY -= 1;
            Aimer.shootingZoneGoalPointY -= 1;
            Aimer.shootingZoneCloseBoundaryY -= 1;
            Aimer.shootingZoneFarBoundaryY -= 1;
            aimer.refreshPoses();
        }
        else if (g2.wasJustPressed(GamepadKeys.Button.Y)) {
            Aimer.targetPoseForAimLeftY += 1;
            Aimer.targetPoseForRpmLeftY += 1;
            Aimer.shootingZoneGoalPointY += 1;
            Aimer.shootingZoneCloseBoundaryY += 1;
            Aimer.shootingZoneFarBoundaryY += 1;
            aimer.refreshPoses();
        }*/

        //Aimer.targetPoseForAimLeftX += 1;

        if (goal == Aimer.Goal.LEFT) {
            if (g2.wasJustPressed(GamepadKeys.Button.X)) {
                localizer.setPose(new Pose2d(currentPose.position, currentPose.heading.log() + Math.toRadians(2)));
            } else if (g2.wasJustPressed(GamepadKeys.Button.Y)) {
                localizer.setPose(new Pose2d(currentPose.position, currentPose.heading.log() - Math.toRadians(2)));
            }
        }
        else {
            if (g2.wasJustPressed(GamepadKeys.Button.X)) {
                localizer.setPose(new Pose2d(currentPose.position, currentPose.heading.log() - Math.toRadians(2)));
            } else if (g2.wasJustPressed(GamepadKeys.Button.Y)) {
                localizer.setPose(new Pose2d(currentPose.position, currentPose.heading.log() + Math.toRadians(2)));
            }
        }

        // Toggle continuous lock
        if (/*g1.wasJustPressed(GamepadKeys.Button.BACK) || g2.wasJustPressed(GamepadKeys.Button.BACK) || */g2.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) {
            aimlock = true;
            manualTurretAim = false;
            /*g1.gamepad.rumbleBlips(2);
            g2.gamepad.rumbleBlips(2);*/
        }
        if (/*g1.wasJustPressed(GamepadKeys.Button.START) || g2.wasJustPressed(GamepadKeys.Button.START) || */g2.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            aimlock = false;
            setMecanumAvoiding(false);
            /*g1.gamepad.rumbleBlips(1);
            g2.gamepad.rumbleBlips(1);*/
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT) || g2.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            aimer.localizeForCloseLeft();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN) || g2.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            aimer.localizeForCloseRight();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_UP) || g2.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            aimer.localizeForFarLeft();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT) || g2.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
            aimer.localizeForFarRight();
        }

        /*if (((targetData[1] <= 62 && aimlock) || (isFarShooting && aimlock)) && !mecanumAvoiding) {
            setMecanumAvoiding(true);
        }*/
    }

    protected double getTargetRPM() {
        return targetRPM;
    }

    // wrapped to (-180, 180)
    protected double wrapAngleNegPos180(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }
    // wrapped to (0, 360)
    protected double wrapAngle360(double angle) {
        return ((angle%360)+360)%360;
    }

    protected void setAimlock(boolean lock) {
        aimlock = lock;
    }

    protected void setRumbledAlready(boolean rumbled) {
        rumbledAlready = rumbled;
    }

    protected void setMecanumAvoiding(boolean mecanumAvoiding) {
        this.mecanumAvoiding = mecanumAvoiding;
    }
}

