package org.firstinspires.ftc.teamcode.auto.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.utils.BotActions;
import org.firstinspires.ftc.teamcode.auto.utils.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.teleop.Bot;
import org.firstinspires.ftc.teamcode.teleop.BotPeriodics;
import org.firstinspires.ftc.teamcode.teleop.MainTeleop;

@Config
@Autonomous(name = "Biobuzz Left Auto", group = "Autonomous")
@Disabled
public class LeftAuto extends LinearOpMode {
    private Hardware hardware;
    private BotActions botActions;
    private MecanumDrive drive;

    private boolean isFarShooting = false;

    //USE SAME LOCALIZATION STYLE AS AIMER (90 degrees faces the goals, 0 degs faces side with red goal, 180 degs faces side with blue goal, +y is towards goals)
    public static double startX = Aimer.fieldSize - RightAutoTwoTip.startX;
    public static double startY = RightAutoTwoTip.startY;
    public static double startAngle = Math.toRadians(-90);
    

    //shoot pos
    public static double shootPosOneX = 16.7 + (Aimer.botWidth / 2);
    public static double shootPosOneY = 48.0 + (Aimer.botLength / 2 + Aimer.botCenterToCenterOfRotOffset); // add the distance from shooter center(localizing from here) to back of bot

    public static double shootPosTwoX = 16.7;
    public static double shootPosTwoY = 48.0; // add the distance from shooter center(localizing from here) to back of bot

    public static double cornerIntakeStartX = Aimer.fieldSize - RightAutoTwoTip.cornerIntakeStartX;
    public static double cornerIntakeStartY = RightAutoTwoTip.cornerIntakeStartY;
    public static double cornerIntakeStartAngle = RightAutoTwoTip.cornerIntakeStartAngle;

    public static double cornerIntakeEndX = Aimer.fieldSize - RightAutoTwoTip.cornerIntakeEndX;
    public static double cornerIntakeEndY = RightAutoTwoTip.cornerIntakeEndY;
    public static double cornerIntakeEndAngle = RightAutoTwoTip.cornerIntakeEndAngle;

    public static double leavePosX = Aimer.fieldSize - RightAutoTwoTip.leavePosX;
    public static double leavePosY = RightAutoTwoTip.leavePosY;


    public static Pose2d startPose = new Pose2d(startX, startY, startAngle);

    public static Pose2d shootPosOne;
    public static Pose2d shootPosTwo;
    public static Pose2d shootPosThree;
    public static Pose2d shootPosFour;
    public static Pose2d shootPosFive;

    public static Pose2d cornerIntakeStart;
    public static Pose2d cornerIntakeEnd;

    public static Pose2d flowerOnePos;
    public static Pose2d flowerTwoPos;

    public static Pose2d teamateIntakePosStart;
    public static Pose2d teamateIntakePosEnd;

    public static Pose2d leavePos;

    public Action madeAuto;

    public void makePoses() {
        // Make Pose2d objects on initialization to be able to be FTC dash tunable

        /*
        startX = Aimer.fieldSize - RightAuto.startX;
        startY = RightAuto.startY;
        startPose = new Pose2d(startX, startY, startAngle);
        */
        startPose = Aimer.leftAutoStartPose;

        cornerIntakeStartX = Aimer.fieldSize - RightAutoTwoTip.cornerIntakeStartX;
        cornerIntakeStartY = RightAutoTwoTip.cornerIntakeStartY;
        cornerIntakeStartAngle = RightAutoTwoTip.cornerIntakeStartAngle;

        cornerIntakeEndX = Aimer.fieldSize - RightAutoTwoTip.cornerIntakeEndX;
        cornerIntakeEndY = RightAutoTwoTip.cornerIntakeEndY;
        cornerIntakeEndAngle = RightAutoTwoTip.cornerIntakeEndAngle;

        leavePosX = Aimer.fieldSize - RightAutoTwoTip.leavePosX;
        leavePosY = RightAutoTwoTip.leavePosY;

        shootPosOne = new Pose2d(shootPosOneX, shootPosOneY, Math.toRadians(180));
        shootPosTwo = new Pose2d(shootPosTwoX, shootPosTwoY, Math.toRadians(0));
        /*shootPosThree = new Pose2d(shootPosThreeX, shootPosThreeY, Math.toRadians(0));
        shootPosFour = new Pose2d(shootPosFourX, shootPosFourY, Math.toRadians(180));
        shootPosFive = new Pose2d(shootPosFiveX, shootPosFiveY, Math.toRadians(180));*/

        cornerIntakeStart = new Pose2d(cornerIntakeStartX, cornerIntakeStartY, Math.toRadians(cornerIntakeStartAngle));
        cornerIntakeEnd = new Pose2d(cornerIntakeEndX, cornerIntakeEndY, Math.toRadians(cornerIntakeEndAngle));

        /*
        flowerOnePos = new Pose2d(flowerOneX, flowerOneY, Math.toRadians(270));
        flowerTwoPos = new Pose2d(flowerTwoX, flowerTwoY, Math.toRadians(180));

        teamateIntakePosStart = new Pose2d(teammateIntakeStartX, teammateIntakeStartY, Math.toRadians(90));
        teamateIntakePosEnd = new Pose2d(teammateIntakeEndX, teammateIntakeEndY, Math.toRadians(90));

         */

        leavePos = new Pose2d(leavePosX, leavePosY, Math.toRadians(180));
    }

    public void makeAuto() {
        drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = drive.actionBuilder(startPose);

        builder = builder
                .stopAndAdd(botActions.startActions(Aimer.Goal.LEFT))
                .stopAndAdd(botActions.flowerIntakeUp())
                .stopAndAdd(botActions.actionSetAimlock(true))
                // preload
                .strafeToSplineHeading(shootPosOne.position, shootPosOne.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                .stopAndAdd(botActions.startIntake())
                .strafeToSplineHeading(cornerIntakeStart.position, cornerIntakeStart.heading.log())
                .strafeToSplineHeading(cornerIntakeEnd.position, cornerIntakeEnd.heading.log())
                .stopAndAdd(botActions.runContinuousIntake())

                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(shootPosTwo.position, shootPosTwo.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))
        /*
                // row 1
                .strafeToSplineHeading(rowOneStart.position, rowOneStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeTo(rowOneEnd.position)
                .stopAndAdd(botActions.runContinuousIntake())
                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x + secondShootRowOffsetX, shootPos.position.y + secondShootRowOffsetY), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Gate intake 1
                .strafeToSplineHeading(gatePoseStart.position, gatePoseStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeToSplineHeading(gatePoseEnd.position, gatePoseEnd.heading.log())
                .waitSeconds(gateWaitSeconds)
                .strafeToSplineHeading(gatePoseOverflow.position, gatePoseOverflow.heading.log())
                .waitSeconds(gateOverflowWaitSeconds)
                .stopAndAdd(botActions.runContinuousIntake())

                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x + gateShootOffsetX, shootPos.position.y + gateShootOffsetY), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Gate intake 2
                .strafeToSplineHeading(gatePoseStart.position, gatePoseStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeToSplineHeading(new Vector2d(gatePoseEndX - gate2YOffset, gatePoseEndY - gate2YOffset), gatePoseEnd.heading.log())
                .waitSeconds(gateWaitSeconds)
                .stopAndAdd(botActions.runContinuousIntake())

                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x + gateShootOffsetX, shootPos.position.y + gateShootOffsetY), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                */

                /*
                // Gate intake 3
                .strafeToSplineHeading(gatePoseStart.position, gatePoseStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeToSplineHeading(new Vector2d(gatePoseEndX - gate2YOffset, gatePoseEndY - gate2YOffset), gatePoseEnd.heading.log())
                .waitSeconds(gateWaitSeconds)
                .stopAndAdd(botActions.runContinuousIntake())

                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x + gateShootOffsetX, shootPos.position.y + gateShootOffsetY), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(false))
                */

                
                /*

                // row 0
                //.strafeToSplineHeading(rowZeroStart.position, rowZeroStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeTo(rowZeroEnd.position)
                .stopAndAdd(botActions.runContinuousIntake())
                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x + 10, shootPos.position.y + 18), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(false));
                */

                /*
                // row 2
                .strafeToSplineHeading(rowTwoStart.position, rowTwoStart.heading.log())
                .stopAndAdd(botActions.startIntake())
                .strafeTo(rowTwoEnd.position)
                .stopAndAdd(botActions.runContinuousIntake())
                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootX + 2, shootY + 2), shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(false))
                 */
                //.strafeToSplineHeading(leavePos.position, leavePos.heading.log())
        
        ;
        madeAuto = builder.build();
    }

    public void runOpMode() throws InterruptedException {
        makePoses();

        hardware = new Hardware(hardwareMap, telemetry, startPose, false);
        drive = hardware.mecanumDrive;
        botActions = new BotActions(hardware, telemetry, this);

        if (madeAuto == null) makeAuto();

        while (opModeInInit() && !isStarted() && !isStopRequested()) {
            //temporarily
            telemetry.addData("Starting on", "Left side");
            telemetry.addData("yo is the auto bilt gng", madeAuto != null);

            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) return;

        try {
            while (opModeIsActive() && !isStopRequested() && madeAuto.run(new com.acmerobotics.dashboard.telemetry.TelemetryPacket())) {
                botActions.actionPeriodic(isFarShooting).run(new com.acmerobotics.dashboard.telemetry.TelemetryPacket());
            }
        }
        finally {
            drive.updatePoseEstimate();
            MainTeleop.startPose = drive.localizer.getPose();
            Bot.startPose = drive.localizer.getPose();
            BotPeriodics.goal = Aimer.Goal.LEFT;
        }
    }
}
