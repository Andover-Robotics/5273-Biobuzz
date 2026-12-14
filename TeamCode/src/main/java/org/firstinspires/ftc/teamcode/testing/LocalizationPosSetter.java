package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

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


    public Pose2d botLocalizationPose = new Pose2d(0, 0, 0);

    private boolean localizedBotLeft = false;
    private boolean localizedBotRight = false;

    public static boolean doneSettingFarFlowerLocalizationPose = false;
    public static boolean doneSettingCloseFlowerLocalizationPose = false;
    public static boolean doneSettingLeftFlowerLocalizationPose = false;
    public static boolean doneSettingRightFlowerLocalizationPose = false;

    public static boolean doneSettingRightAutoStartPose = false;
    public static boolean doneSettingLeftAutoStartPose = false;

    public static boolean showXAndYCoordinates = true;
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

        if (g1.getButton(GamepadKeys.Button.LEFT_BUMPER)) {
            botLocalizationPose = localizer.getPose();
            aimer.localizeForTwoUpOneLateralLeft();
            localizedBotLeft = true;
            localizedBotRight = false;
        }
        else if (g1.getButton(GamepadKeys.Button.RIGHT_BUMPER)) {
            botLocalizationPose = localizer.getPose();
            aimer.localizeForTwoUpOneLateralRight();
            localizedBotLeft = false;
            localizedBotRight = true;
        }

        if (g1.wasJustPressed(GamepadKeys.Button.Y)) {
            showXAndYCoordinates = !showXAndYCoordinates;
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            doneSettingFarFlowerLocalizationPose = true;
            aimer.setLocalizationPoseFarFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            doneSettingCloseFlowerLocalizationPose = true;
            aimer.setLocalizationPoseCloseFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            doneSettingLeftFlowerLocalizationPose = true;
            aimer.setLocalizationPoseLeftFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
            doneSettingRightFlowerLocalizationPose = true;
            aimer.setLocalizationPoseRightFlower(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.B)) {
            doneSettingRightAutoStartPose = true;
            aimer.setRightAutoStartPos(localizer.getPose());
        }

        if (g1.wasJustPressed(GamepadKeys.Button.A)) {
            doneSettingLeftAutoStartPose = true;
            aimer.setLeftAutoStartPos(localizer.getPose());
        }

        // ========== TELEMETRY ==========

        now = System.currentTimeMillis();

        telemetry.addLine("Press Y to toggle telemetry for x and y coordinates");

        if (localizedBotLeft) {
            telemetry.addLine("Bot localized to two up, one right on the left side");
            telemetry.addData("x: ", botLocalizationPose.position.x);
            telemetry.addData("y: ", botLocalizationPose.position.y);
            telemetry.addData("heading: ", botLocalizationPose.heading.log() * 180 / Math.PI);
        }
        else if (localizedBotRight) {
            telemetry.addLine("Bot localized to two up, one left on the right side");
            telemetry.addData("x: ", botLocalizationPose.position.x);
            telemetry.addData("y: ", botLocalizationPose.position.y);
            telemetry.addData("heading: ", botLocalizationPose.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Localize the Bot, it is not localized yet\n");
        }


        if (doneSettingCloseFlowerLocalizationPose) {
            telemetry.addLine("Close flower is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.localizationPoseFlowerClose.position.x);
                telemetry.addData("y: ", Aimer.localizationPoseFlowerClose.position.y);
            }
            telemetry.addData("heading: ", Aimer.localizationPoseFlowerClose.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Close Flower localization Pose is at default value");
        }

        if (doneSettingRightFlowerLocalizationPose) {
            telemetry.addLine("Right flower is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.localizationPoseFlowerRight.position.x);
                telemetry.addData("y: ", Aimer.localizationPoseFlowerRight.position.y);
            }
            telemetry.addData("heading: ", Aimer.localizationPoseFlowerRight.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Right Flower localization Pose is at default value");
        }

        if (doneSettingLeftFlowerLocalizationPose) {
            telemetry.addLine("Left flower is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.localizationPoseFlowerLeft.position.x);
                telemetry.addData("y: ", Aimer.localizationPoseFlowerLeft.position.y);
            }
            telemetry.addData("heading: ", Aimer.localizationPoseFlowerLeft.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Left Flower localization Pose is at default value");
        }

        if (doneSettingFarFlowerLocalizationPose) {
            telemetry.addLine("Far flower is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.localizationPoseFlowerFar.position.x);
                telemetry.addData("y: ", Aimer.localizationPoseFlowerFar.position.y);
            }
            telemetry.addData("heading: ", Aimer.localizationPoseFlowerFar.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Far Flower localization Pose is at default value");
        }

        if (doneSettingRightAutoStartPose) {
            telemetry.addLine("Right Auto start pose is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.rightAutoStartPose.position.x);
                telemetry.addData("y: ", Aimer.rightAutoStartPose.position.y);
            }
            telemetry.addData("heading: ", Aimer.rightAutoStartPose.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Right Auto start pose is at default value");
        }

        if (doneSettingLeftAutoStartPose) {
            telemetry.addLine("Left Auto start pose is set: ");
            if (showXAndYCoordinates) {
                telemetry.addData("x: ", Aimer.leftAutoStartPose.position.x);
                telemetry.addData("y: ", Aimer.leftAutoStartPose.position.y);
            }
            telemetry.addData("heading: ", Aimer.leftAutoStartPose.heading.log() * 180 / Math.PI);
        }
        else {
            telemetry.addLine("Left Auto Start Pose is at default value");
        }

        telemetry.addData("\nLoop time: ", now - lastTick);
        telemetry.update();
        lastTick = now;
    }
}

