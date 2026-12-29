package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;


@Config
public class Bot extends BotPeriodics {
    // haptics & lights

    Servo rgbShootIndicator; // Tells you if you can shoot it
    public static double colorBad = 0.29;
    public static double colorGood = 0.5825;
    public static double colorInRiskOfWrapAround = .7;

    private boolean finishedInitialGateClose = false;
    public static boolean useInitialBackwardsTransfer = false;
    private long teleOpStartTime;
    public static long timeToReverseTransferAfterStartBeforeCloseGate = 400; // ms

    public static double withinRpmRangeToFire = 350; // tune
    public static double withinRpmRangeRGBIndicator = 150; // tune
    public static double minMsWithinRangeToFire = 75;
    public static double FIRE_TIME = 1.25; // sec
    public static double FIRE_TWO_TIME = 0.80; // sec

    public static boolean nextFireShootTwo = false;

    public static double EJECT_TIME = 0.03; // sec
    public static double STOP_TIME_AFTER_EJECT_5TH= 0.05; // sec
    public static double INTAKE_TIME_AFTER_STOP_TIME= 0.1; // sec

    public static double SHOOT_TRIGGER_TRAVEL_DIST = 0.2;

    public static Pose2d startPose = new Pose2d(Aimer.fieldSize, 0, 0);

    public Bot(HardwareMap hardwareMap, Telemetry tele, Localizer localizer, Gamepad gamepad1, Gamepad gamepad2, boolean twoMovement, boolean isFarShooting) {
        super(hardwareMap, tele, localizer, gamepad1, gamepad2, twoMovement, isFarShooting);
        rgbShootIndicator = hardwareMap.get(Servo.class, "rgb-shoot-indicator");
    }

    public void teleopInit() {
        outtake.stop();
    }

    public void teleopStart(){
        teleOpStartTime = System.currentTimeMillis();
        if (useInitialBackwardsTransfer)
            initialBackwardsTransfer = true;
        else
            initialBackwardsTransfer = false;

        turret.initialize();
        intake.setFlowerIntakeUp();
        aimer.localize(startPose);

        if (!drivetrainAim) {
            aimlock = true;
        } // else, initial value

        if (goal == Aimer.Goal.LEFT) {
            aimer.setLeftTarget();
        }
        else {
            aimer.setRightTarget();
        }
    }

    public void teleopTick(boolean isFarShooting)
    {
        if (!finishedInitialGateClose && System.currentTimeMillis() >= teleOpStartTime + timeToReverseTransferAfterStartBeforeCloseGate) {
            storage.closeGate();
            initialBackwardsTransfer = false;
            finishedInitialGateClose = true;
        }

        boolean inShootingZone = aimer.withinShootIndicationZone();

        handlePeriodics();
        handleOuttakeActions(inShootingZone);
        handleIntakeFeedbackAndActions();
        handleRGBShootIndicator(inShootingZone);
    }

    // MAINLINE HANDLERS
    private void handleIntakeFeedbackAndActions() {
        if(useCurrentSensingForAimlock && currentlyCheckingForFullStorage && storage.isFull()){
            if (!manualTurretAim && constantAimlock)
                setAimlock(true);

            if (!rumbledAlready) {
                g1.gamepad.rumbleBlips(TeleopConstants.Gamepad.FULL_WARNING_RUMBLES);
                g2.gamepad.rumbleBlips(TeleopConstants.Gamepad.FULL_WARNING_RUMBLES);

                setRumbledAlready(true);
            }
        }

        // Automation where you automatically run eject action when you detect 5 balls using current
        if (!actionHost.isActionTwoRunning() && (g1.wasJustPressed(GamepadKeys.Button.A) || (currentlyCheckingForFullStorage && storage.hasFive()))) {
            actionHost.startActionTwo(actionEjectFifth());
        }
    }

    private void handleOuttakeActions(boolean inShootingZone) {
        boolean turretNotInDeadzone= !turret.inWrapAroundZone();

        if (g2.wasJustPressed(GamepadKeys.Button.B)) {
            nextFireShootTwo = !nextFireShootTwo;
            g1.gamepad.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
            g2.gamepad.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }

        if (inShootingZone && turretNotInDeadzone && !actionHost.isActionOneRunning() && aimlock) {
            if (g2.wasJustPressed(GamepadKeys.Button.A) || g1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > SHOOT_TRIGGER_TRAVEL_DIST) {
                if (nextFireShootTwo) {
                    actionHost.startActionOne(actionFireTwo());
                    nextFireShootTwo = false;
                    g1.gamepad.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
                    g2.gamepad.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
                } else
                    actionHost.startActionOne(actionFire());

                if (drivetrainAim || !constantAimlock) {
                    aimlock = false;
                    setMecanumAvoiding(false);
                }
            }
        }
    }

    private void handleRGBShootIndicator(boolean inShootingZone) {
        boolean rpmGood = Math.abs(targetRPM - outtake.getMeasuredRPM()) <= withinRpmRangeRGBIndicator;
        boolean turretGood = !turret.closeToWrapAroundZone();

        if (inShootingZone && rpmGood) {
            if (turretGood)
                rgbShootIndicator.setPosition(colorGood);
            else
                rgbShootIndicator.setPosition(colorInRiskOfWrapAround);
        }
        else {
            rgbShootIndicator.setPosition(colorBad);
        }
    }

    @Override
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
            if (localizer.getPose().position.x <= Aimer.fieldSize / 2 && !manuallySelectRight) {
                // Anytime you cross the half your manual selection goes back to automatic
                manuallySelectLeft = false;
                manuallySelectRight = false;
                aimer.setLeftTarget();
                goal = Aimer.Goal.LEFT;
            }
            else if (localizer.getPose().position.x > Aimer.fieldSize / 2 && !manuallySelectLeft) {
                manuallySelectLeft = false;
                manuallySelectRight = false;
                aimer.setRightTarget();
                goal = Aimer.Goal.RIGHT;
            }
        }
    }

    private Action actionFire() {
        Action shootingAction = new SequentialAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return !outtake.inRange(withinRpmRangeToFire, minMsWithinRangeToFire);
                },
                new InstantAction(() -> intake.run(true)),
                new InstantAction(() -> storage.runTransfer(true)),
                new InstantAction(storage::openGate),
                new SleepAction(FIRE_TIME),
                new InstantAction(storage::closeGate),
                new InstantAction(intake::stop),
                new InstantAction(storage::stopTransfer),
                new InstantAction(() -> setRumbledAlready(false))
        );

        return new ParallelAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return shootingAction.run(packet);
                }
        );
    }

    private Action actionFireTwo() {
        Action shootingAction = new SequentialAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return !outtake.inRange(withinRpmRangeToFire, minMsWithinRangeToFire);
                },
                new InstantAction(() -> storage.runTransfer(true)),
                new InstantAction(storage::openGate),
                new SleepAction(FIRE_TWO_TIME),
                new InstantAction(storage::closeGate),
                new InstantAction(storage::stopTransfer),
                new InstantAction(() -> setRumbledAlready(false))
        );

        return new ParallelAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return shootingAction.run(packet);
                }
        );
    }

    private Action actionEjectFifth() {
        return new SequentialAction(
                new InstantAction(intake::runBackwards),
                new SleepAction(EJECT_TIME),
                new InstantAction(intake::stop),
                new SleepAction(STOP_TIME_AFTER_EJECT_5TH),
                new InstantAction(intake::run),
                new SleepAction(INTAKE_TIME_AFTER_STOP_TIME),
                new InstantAction(intake::stop)
        );
    }
}
