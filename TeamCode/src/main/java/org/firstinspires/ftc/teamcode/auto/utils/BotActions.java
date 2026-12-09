package org.firstinspires.ftc.teamcode.auto.utils;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Storage;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.limelight.AprilTag;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

@Config
public class BotActions {
    private final OpMode opMode;
    private final Telemetry telemetry;
    private final Intake intake;
    private final Storage storage;
    private final Outtake outtake;
    private final Turret turret;
    private final Aimer aimer;
    public final AprilTag aprilTag;
    private final Localizer localizer;

    private boolean aimlock = false;
    private long lastAimUpdate = 0;
    private static final long AIM_UPDATE_INTERVAL_MS = 0;
    public static double FIRE_TIME = 1.267;
    protected double[] targetData = {0,0,0};
    public static double withinRpmRange = 200;
    public static double minMsWithinRangeToFire = 75;
    public static double targetRPM = 0;
    private double turnCorrection = 0.0;
    private double bearingTurnCorrection = 0.0;


    public static double cooldownFeedbackIntake = 0;
    //public static double quickspinRpmScale = 0.93;
    private double lastTurnCorrection;
    private int obeliskId = 0;
    private long now = 0;

    public BotActions(
            Hardware hardware,
            Telemetry telemetry,
            OpMode opMode
    ) {
        this.intake = hardware.intake;
        this.outtake = hardware.outtake;
        this.turret = hardware.turret;
        this.aprilTag = hardware.aprilTag;
        this.aimer = hardware.aimer;
        this.localizer = hardware.mecanumDrive.localizer;
        this.storage = hardware.storage;
        this.telemetry = telemetry;
        this.opMode = opMode;
    }

    public Action startIntake() {
        return new ParallelAction(
                new InstantAction(intake::runIntakeAuto),
                new InstantAction(() -> storage.runTransfer()) // isFarShooting doesn't matter when intaking
        );
    }

    public Action runContinuousIntake() {
        return new ParallelAction(
                new InstantAction(intake::runSlowForAuto),
                new InstantAction(storage::stopTransfer)
        );
    }

    public Action startOuttake(Vector2d pos, double headingRadians) {
        return new InstantAction(() -> outtake.set(getTargetRPM()/** quickspinRpmScale*/));
    }

    /* public Action stopOuttake() {
        return new InstantAction(() -> outtake.stop());
    }*/

    public Action actionSetAimlock(boolean aimlock) {
        return new InstantAction(() -> setAimlock(aimlock));
    }

    public Action actionOuttake(boolean isFarShooting) {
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
                new InstantAction(storage::stopTransfer),
                new InstantAction(() -> setAimlock(false))
        );

        // Remove shootingAction from the constructor array
        // so it only gets evaluated exactly once inside the lambda wrapper
        return new ParallelAction(
                packet -> {
                    outtake.set(getTargetRPM());
                    return shootingAction.run(packet);
                }
        );
    }

    public Action actionPeriodic(boolean isFarShooting) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                localizer.update();
                outtake.set(targetRPM);
                outtake.periodic();

                /* mecanum aim needs turncorrection
                targetData = aimer.calculateLocalizedData();
                lastTurnCorrection = targetData[0];
                targetRPM = outtake.getRegressionRPM(targetData[1]);
                bearingTurnCorrection = targetData[2];
                turnCorrection = lastTurnCorrection;
                 */
                now = System.currentTimeMillis();

                if (now - lastAimUpdate >= AIM_UPDATE_INTERVAL_MS) {
                    lastAimUpdate = now;
                    targetData = aimer.calculateLocalizedData();
                    targetRPM = outtake.getRegressionRPM(targetData[0]);
                    bearingTurnCorrection = targetData[1];
                }

                if (aimlock)
                    turret.rotate(bearingTurnCorrection);

                return true;
            }
        };
    }

    public Action startActions(Aimer.Goal goal) {
        if (goal == Aimer.Goal.LEFT) {
            return new SequentialAction (
                    new InstantAction(aimer::setLeftTarget),
                    new InstantAction(storage::closeGate),
                    new InstantAction(turret::initialize),
                    new InstantAction(intake::runSlow),
                    new InstantAction(() -> setAimlock(true))
            );
        }
        else {
            return new SequentialAction(
                    new InstantAction(aimer::setRightTarget),
                    new InstantAction(storage::closeGate),
                    new InstantAction(turret::initialize),
                    new InstantAction(intake::runSlow),
                    new InstantAction(() -> setAimlock(true))
            );
        }
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public void setAimlock(boolean aimlock) {
        this.aimlock = aimlock;
    }

    public int getObeliskId() {
        return obeliskId;
    }

}
