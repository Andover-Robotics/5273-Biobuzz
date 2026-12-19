package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.teleop.Bot.SHOOT_TRIGGER_TRAVEL_DIST;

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

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;

// TODO: Shoot on the move flight time regression testing

@Config
public class BotForRegression extends BotPeriodicsRegression{
    // haptics & lights
    private boolean finishedInitialGateClose = false;
    public static boolean useInitialBackwrdsTransfer = false;
    private long teleOpStartTime;
    public static long timeToReverseTransferAfterStartBeforeCloseGate = 500; // ms

    public static double withinRpmRange = 350; // tune, responsiveness over accuracy
    public static double minMsWithinRangeToFire = 75;
    public static double FIRE_TIME = 1.25; // sec
    public static double FIRE_TWO_TIME = 0.80; // sec

    public static double EJECT_TIME = 0.03; // sec
    public static double STOP_TIME_AFTER_EJECT_5TH= 0.05; // sec
    public static double INTAKE_TIME_AFTER_STOP_TIME= 0.1; // sec

    public static Pose2d startPose = new Pose2d(Aimer.fieldSize, 0, 0);

    public BotForRegression(HardwareMap hardwareMap, Telemetry tele, Localizer localizer, Gamepad gamepad1, Gamepad gamepad2, boolean twoMovement, boolean isFarShooting) {
        super(hardwareMap, tele, localizer, gamepad1, gamepad2, twoMovement, isFarShooting);
        hardwareMap.voltageSensor.iterator().next().getVoltage(); // ensure voltage sensor is initialized before teleop starts
    }

    public void teleopInit() {
        outtake.stop();
    }

    public void teleopStart(){
        teleOpStartTime = System.currentTimeMillis();

        if (useInitialBackwrdsTransfer)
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

        handlePeriodics();
        handleOuttakeActions();
        handleIntakeFeedbackAndActions();
    }

    // MAINLINE HANDLERS
    private void handleIntakeFeedbackAndActions() {
        if(useCurrentSensingForAimlock && currentlyCheckingForFullStorage && storage.isFull()){
            if (!manualTurretAim)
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

    private void handleOuttakeActions() {
        if (!actionHost.isActionOneRunning() && aimlock) {
            if (g2.wasJustPressed(GamepadKeys.Button.A) || g1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > SHOOT_TRIGGER_TRAVEL_DIST)
                actionHost.startActionOne(actionFire());

            else if (g2.wasJustPressed(GamepadKeys.Button.B))
                actionHost.startActionOne(actionFireTwo());

            if (drivetrainAim) {
                setAimlock(false);
                setMecanumAvoiding(false);
            }
        }
    }

    @Override
    protected void handleGoalSelection() {
        if (g1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER) || g2.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) {
            aimer.setLeftTarget();
            g1.gamepad.setLedColor(0, 0, 1, TeleopConstants.Gamepad.GAMEPAD_LIGHT_COLOR_DURATION);
            goal = Aimer.Goal.LEFT;
        }
        if (g1.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER) || g2.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            aimer.setRightTarget();
            g1.gamepad.setLedColor(1, 0, 0, TeleopConstants.Gamepad.GAMEPAD_LIGHT_COLOR_DURATION);
            goal = Aimer.Goal.RIGHT;
        }
    }

    private Action actionFire() {
        Action shootingAction = new SequentialAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return !outtake.inRange(withinRpmRange, minMsWithinRangeToFire);
                },
                new InstantAction(() -> intake.run(true)),
                new InstantAction(() -> storage.runTransfer(true)),
                new InstantAction(storage::openGate),
                new SleepAction(FIRE_TIME),
                new InstantAction(storage::closeGate),
                new InstantAction(intake::stop),
                new InstantAction(outtake::stop),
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
                    return !outtake.inRange(withinRpmRange, minMsWithinRangeToFire);
                },
                new InstantAction(() -> storage.runTransfer(true)),
                new InstantAction(storage::openGate),
                new SleepAction(FIRE_TWO_TIME),
                new InstantAction(storage::closeGate),
                new InstantAction(outtake::stop),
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
//hi
