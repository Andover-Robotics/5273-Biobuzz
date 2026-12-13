package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.Localizer;
import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.subsystems.limelight.AprilTag;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;

@Config
@TeleOp(name = "Localization Pose Setter", group = "AA_main")
public class LocalizationPosSetter extends LinearOpMode {

    private Movement movement;
    private AprilTag aprilTag;
    private Aimer aimer;
    private Localizer localizer;

    public static boolean fieldCentric = false;
    private long now = 0;
    private long lastTick = 0;
    /*
        ASSIGN THE POSITIONS FOR LOCALIZATION, AND AUTO START POSITION
        Before the match:
        1. Localize the back right/left corner of the bot (not including screws) to the
           corner of the tile two tiles up one tile left/right (where the four tiles meet)

        2. Set the localization positions for the flowers that you can (the closest 1 to 2 from your auto start pos)

        3. Go to auto start position and set the localization pose

        4. Stop opmode and, without moving the bot as its already in start pose,
           initialize auto for perfect auto localization

        As long as java runtime doesn't restart, the ntatic variable pose update will stay
        Going into Configure Robot and going back gives the notification "Restarting Robot",
        but the Java runtime doesn't stop so the static pose var stays
        Pushing or swapping batteries wipes the static pose vars as it restarts the runtime
    */
    private static Pose2d startPose = new Pose2d(0, 0, Math.toRadians(0));

    /*
        ASSIGN THE POSITIONS FOR LOCALIZATION, AND AUTO START POSITION
        Before the match:
        1. Localize the back right/left corner of the bot (not including screws) to the corner of the tile two tiles up one tile left/right (where the four tiles meet)
        2. Set the localization positions for the flowers that you can (the closest 1 to 2 from your auto start pos)
        3. Go to auto start position and set the auto localization start pose
        4. Stop opmode and, without moving the bot as its already in start pose, initialize auto for perfect auto localization
    */

    @Override
    public void runOpMode() throws InterruptedException {
        localizer = new MecanumDrive(hardwareMap, startPose).localizer;
        movement = new Movement(hardwareMap, localizer);
        aprilTag = new AprilTag(hardwareMap);
        boolean isFarShooting = false;
        aimer = new Aimer(localizer, isFarShooting, null);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        
        GamepadEx gp1 = new GamepadEx(gamepad1);
        GamepadEx gp2 = new GamepadEx(gamepad2);

        waitForStart();
        while (opModeIsActive()) {
            gp1.readButtons();
            gp2.readButtons();
            teleopTick(gp1, gp2, telemetry);
        }
    }

    public void teleopTick(GamepadEx g1, GamepadEx g2, Telemetry telemetry) {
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

        localizer.update();

        if (g1.getButton(GamepadKeys.Button.BACK))
            aimer.localizationForTwoUpOneLateralLeft();
        else if (g1.getButton(GamepadKeys.Button.START))
            aimer.localizationForTwoUpOneLateralRight();


        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            aimer.setLocalizationPoseFarFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            aimer.setLocalizationPoseCloseFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            aimer.setLocalizationPoseLeftFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
            aimer.setLocalizationPoseRightFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.B)) {
            aimer.setRightAutoStartPos(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.A)) {
            aimer.setLeftAutoStartPos(localizer.getPose());
        }

        // ========== TELEMETRY ==========

        telemetry.addData("Loop time: ", now - lastTick);
        telemetry.update();
        lastTick = now;
    }
}

