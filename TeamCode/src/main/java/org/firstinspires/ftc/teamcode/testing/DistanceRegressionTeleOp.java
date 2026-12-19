package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.subsystems.Utils.BotVoltage;
import org.firstinspires.ftc.teamcode.subsystems.limelight.AprilTag;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.Storage;

@Config
@Utility(name = "DistanceRegressionTeleOp")
public class DistanceRegressionTeleOp extends LinearOpMode {

    private BotVoltage botVoltage;
    private Intake intake;
    private Storage storage;
    private Outtake outtake;
    private Movement movement;

    private Turret turret;
    //private AprilTag aprilTag;
    private Aimer aimer;
    private MecanumDrive drive;

    private long lastAimUpdate = 0;
    private double lastTurnCorrection = 0;
    private double bearingTurnCorrection = 0; // newest tick value
    private double turnCorrection = 0;
    private double goalHeading = 0;

    public static double shooterRPM = 1000;
    public static boolean isFarShooting = false;

    private boolean drivetrainAim = false;
    private boolean continuousAprilTagLock = false;
    private boolean fieldCentric = false;

    private double[] targetData = {0,0,0,0};
    private static final long AIM_UPDATE_INTERVAL_MS = 20;
    private static String colorGoalSelected = "Red";

    private long lastTick = 0;
    private long now = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        botVoltage = new BotVoltage(hardwareMap);
        intake = new Intake(hardwareMap, botVoltage);
        storage = new Storage(hardwareMap, intake, botVoltage);
        outtake = new Outtake(hardwareMap, botVoltage, Outtake.Mode.RPM);
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        movement = new Movement(hardwareMap, drive.localizer);
        turret = new Turret(hardwareMap);

        //aprilTag = new AprilTag(hardwareMap);
        aimer = new Aimer(drive.localizer, isFarShooting, outtake);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        GamepadEx gp1 = new GamepadEx(gamepad1);
        GamepadEx gp2 = new GamepadEx(gamepad2);

        startServos();
        waitForStart();

        while (opModeIsActive()) {

            gp1.readButtons();
            gp2.readButtons();

            teleopTick(gp1, gp2, telemetry);
        }
    }

    private void startServos() {
        storage.closeGate();
        intake.setFlowerIntakeUp();
    }

    public void teleopTick(GamepadEx g1, GamepadEx g2, Telemetry telemetry) {
        drive.updatePoseEstimate();
        botVoltage.readVoltage();
        outtake.periodic();

        targetData = aimer.calculateAllLocalizedData();

        lastTurnCorrection = targetData[0];
        //shooterRPM = outtake.getRegressionRPM(data[1]);
        bearingTurnCorrection = targetData[2];
        goalHeading = targetData[3];

        turnCorrection = lastTurnCorrection;

        if (continuousAprilTagLock) {
            if (drivetrainAim) {
                if (fieldCentric) {
                    movement.teleopTickFieldCentric(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            turnCorrection,
                            false
                    );
                } else {
                    movement.teleopTick(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            turnCorrection
                    );
                }
            } else {
                if (fieldCentric) {
                    movement.teleopTickFieldCentric(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            0,
                            false
                    );
                } else {
                    movement.teleopTick(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            0
                    );
                }

                turret.rotate(bearingTurnCorrection);
            }
        }
        else {
                // No lock in
                if (fieldCentric) {
                    movement.teleopTickFieldCentric(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            0,
                            false
                    );
                } else {
                    movement.teleopTick(
                            g1.getLeftX(),
                            g1.getLeftY(),
                            g1.getRightX(),
                            0
                    );
                }
        }

        if (g1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > .01 || g2.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > .01) {
            intake.run(true);
            storage.runTransfer(true);
            storage.updateForIfFull();
        }
        else if (g2.getButton(GamepadKeys.Button.B)) {
            storage.runTransfer();
            intake.stop();
        }
        else {
            intake.stop();
            storage.stopTransfer();
        }

        if (g1.wasJustPressed(GamepadKeys.Button.Y)) {
            aimer.localizeForCustom();
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            aimer.localizeForLeftFlower();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            aimer.localizeForCloseFlower();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            aimer.localizeForFarFlower();
        }
        else if (g1.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
            aimer.localizeForRightFlower();
        }


        if (g2.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.01)
            outtake.set(shooterRPM);
        else
            outtake.stop();

        if (g2.wasJustPressed(GamepadKeys.Button.DPAD_UP))
            storage.openGate();

        if (g2.wasJustPressed(GamepadKeys.Button.DPAD_DOWN))
            storage.closeGate();

        if (g2.wasJustPressed(GamepadKeys.Button.DPAD_LEFT))
            //aprilTag.scanObeliskTag();

        if (g2.wasJustPressed(GamepadKeys.Button.X)) {
            intake.setFlowerIntakeDown();
        }
        else if (g2.wasJustPressed(GamepadKeys.Button.Y)) {
            intake.setFlowerIntakeUp();
        }

        if (g1.wasJustPressed(GamepadKeys.Button.A)) {
            continuousAprilTagLock = true;
            //aprilTag.setCurrentCameraScannedId(0);
        }

        if (g1.wasJustPressed(GamepadKeys.Button.B)) {
            continuousAprilTagLock = false;
        }

        if (g1.wasJustPressed(GamepadKeys.Button.X)) {
            if (colorGoalSelected.equals("Blue"))
                aimer.localizeForLeftFlower();
            else if (colorGoalSelected.equals("Red"))
                aimer.localizeForCloseFlower();
            else {
                aimer.localizeForLeftFlower();
            }
        }

        if (g1.wasJustPressed(GamepadKeys.Button.BACK)) {
            //aprilTag.setPipeline(0);
            colorGoalSelected = "Blue";
        }

        if (g1.wasJustPressed(GamepadKeys.Button.START)) {
            //aprilTag.setPipeline(1);
            colorGoalSelected = "Red";
        }


        telemetry.addData("Bot voltage: ", botVoltage.getVoltage());
        telemetry.addData("Voltage Compensated Transfer Power: ", storage.getPower());
        telemetry.addData("Voltage Compensated Intake Power: ", intake.getPower());
        /*telemetry.addData("Turret position ", turret.getPosition());
        telemetry.addData("In wrap around zone is: ", turret.inWrapAroundZone());
        telemetry.addData("Close to wrap around zone is: ", turret.closeToWrapAroundZone());
        telemetry.addData("Target RPM", shooterRPM);
        telemetry.addData("Measured RPM", outtake.getMeasuredRPM());
        telemetry.addData("April Lock", continuousAprilTagLock);
        telemetry.addData("Alliance", colorGoalSelected);
        telemetry.addData("x", drive.localizer.getPose().position.x);
        telemetry.addData("y", drive.localizer.getPose().position.y);
        telemetry.addData("heading (deg)", Math.toDegrees(drive.localizer.getPose().heading.log()));
        telemetry.addData("Goal heading (deg)", goalHeading);
        telemetry.addData("heading error (deg)", bearingTurnCorrection);
        telemetry.addData("targetPose for Aim x", Aimer.targetPoseAim.position.x);
        telemetry.addData("targetPose for Aim y", Aimer.targetPoseAim.position.y);

        telemetry.addData("Loop time: ", now - lastTick);
        telemetry.addData("Transfer Current", storage.getTransferCurrent());
        telemetry.addData("Intake Current", storage.getIntakeCurrent());
        telemetry.addData("Total Current", storage.getCurrent());*/
        telemetry.update();
        lastTick = now;
    }
}
