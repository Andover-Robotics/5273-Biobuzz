package org.firstinspires.ftc.teamcode.auto.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.utils.BotActions;
import org.firstinspires.ftc.teamcode.auto.utils.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.teleop.Bot;
import org.firstinspires.ftc.teamcode.teleop.BotPeriodics;
import org.firstinspires.ftc.teamcode.teleop.MainTeleop;

import java.util.Arrays;

@Config
@Autonomous(name = "Biobuzz Right Auto Two Tip", group = "Autonomous")
public class RightAutoTwoTip extends LinearOpMode {
    private Hardware hardware;
    private BotActions botActions;
    private MecanumDrive drive;

    private boolean isFarShooting = false;

    // Default velocity constraints in mecanumDrive is currently 70 in/s and 180 degrees/s
    // Default accel constraints in mecanumDrive is currently 70in/s/s and 180 degrees/s/s

    /*
    works with velocityconstraint
    AccelConstraint softApproachAccel = (v, pose, path, disp) -> {
        if (disp >= path.length() * 0.6) {
            return 20.0; // softer speed change in the final 40% of the segment
        }
        return Double.POSITIVE_INFINITY; // use default acceleration earlier
    };
     */

    //USE SAME LOCALIZATION STYLE AS AIMER (90 degrees faces the goals, 0 degs faces side with red goal, 180 degs faces side with blue goal, +y is towards goals)
    public static double startX = Aimer.fieldSize + (Aimer.botWidth / 2);
    public static double startY = 46.678 + (Aimer.botLength / 2 + Aimer.botCenterToCenterOfRotOffset);
    public static double startAngle = -90;

    public static double waitBeforeFirstOuttake = 1.0;

    //shoot pos
    public static double shootPosOneX = Aimer.fieldSize - 16.7 + (Aimer.botWidth / 2);
    public static double shootPosOneY = 48.0 + (Aimer.botLength / 2 + Aimer.botCenterToCenterOfRotOffset); // add the distance from shooter center(localizing from here) to back of bot

    public static double shootTwoDodgePosOneX = 0;
    public static double shootTwoDodgePosOneY = 0;
    public static double shootTwoDodgePosOneHeading = 0;

    public static double shootPosTwoX = 16.7;
    public static double shootPosTwoY = 48.0; // add the distance from shooter center(localizing from here) to back of bot

    public static double shootPosThreeX = 4 + Aimer.botWidth / 2;
    public static double shootPosThreeY = 36;

    public static double shootFourDodgePosOneX = 0;
    public static double shootFourDodgePosOneY = 0;
    public static double shootFourDodgePosOneHeading = 0;

    public static double shootPosFourX = Aimer.fieldSize - Aimer.botWidth / 2;
    public static double shootPosFourY = 48;

    public static double shootPosFiveX = Aimer.fieldSize - Aimer.botWidth / 2;
    public static double shootPosFiveY = 48;

    public static double cornerIntakeStartX = Aimer.fieldSize - (Aimer.botWidth / 2);
    public static double cornerIntakeStartY = 14 + (Aimer.botLength / 2);
    public static double cornerIntakeStartAngle = -90;
    public static double cornerIntakeStartTransVelConstraint = 40;

    public static double cornerIntakeEndX = Aimer.fieldSize - (Aimer.botWidth / 2);
    public static double cornerIntakeEndY = (Aimer.botLength / 2);
    public static double cornerIntakeEndAngle = -90;

    public static double cornerIntakeEndTransVelConstraint = 20;
    public static double cornerIntakeEndAngularVelConstraint = 60; // degrees
    public static double cornerIntakeEndTransAccelConstraint = 30;

    public static double flowerOneStartX = 15 + Aimer.botWidth / 2;
    public static double flowerOneStartY = 48;

    public static double flowerOneEndX = (Aimer.fieldSize - 50);
    public static double flowerOneEndY = 15;

    public static double flowerTwoDodgePosOneX = 44;
    public static double flowerTwoDodgePosOneY = 34;
    public static double flowerTwoDodgePosOneHeading = -50;

    public static double flowerTwoStartX = (Aimer.fieldSize - 50);
    public static double flowerTwoStartY = 8;

    public static double flowerTwoEndX = 8;
    public static double flowerTwoEndY = 48;

    public static double flowerStartTransVelConstraint = 40;

    public static double flowerEndTransVelConstraint = 20;
    public static double flowerEndAngularVelConstraint = 60;
    public static double flowerEndTransAccelConstraint = 30;

    public static double teammateIntakeStartX = 16;
    public static double teammateIntakeStartY = 20 + Aimer.botLength;
    public static double teammateIntakeEndX = 16;
    public static double teammateIntakeEndY = Aimer.botLength;

    public static double flowerAfterTimeActionSeconds = 0.0;
    public static double flowerWaitSeconds = 2.0;

    public static double toLeavePosOneX = 30.0;
    public static double toLeavePosOneY = 26.0;
    public static double toLeavePosOneHeading = 0;

    public static double toLeavePosTwoX = 70.6;
    public static double toLeavePosTwoY = 18.2;
    public static double toLeavePosTwoHeading = 0;

    public static double toLeavePosThreeX = 70.6;
    public static double toLeavePosThreeY = 8.2;
    public static double toLeavePosThreeHeading = 0;

    public static double leavePosX = 43.0;
    public static double leavePosY = 11;

    public static double parkTransVelConstraint = 20;
    public static double parkAngularVelConstraint = 60;
    public static double parkTransAccelConstraint = 30;


    public static Pose2d startPose = new Pose2d(startX, startY, Math.toRadians(startAngle));

    public static Pose2d shootPosOne;

    public static Pose2d shootTwoDodgePosOne;
    public static Pose2d shootPosTwo;

    public static Pose2d shootPosThree;

    public static Pose2d shootFourDodgePosOne;
    public static Pose2d shootPosFour;

    public static Pose2d shootPosFive;

    public static Pose2d cornerIntakeStart;
    public static Pose2d cornerIntakeEnd;

    public static Pose2d flowerOneStartPos;
    public static Pose2d flowerOneEndPos;

    public static Pose2d flowerTwoDodgePosOne;
    public static Pose2d flowerTwoStartPos;
    public static Pose2d flowerTwoEndPos;

    public static Pose2d teamateIntakePosStart;
    public static Pose2d teamateIntakePosEnd;


    public static Pose2d toLeavePosOne;
    public static Pose2d toLeavePosTwo;
    public static Pose2d toLeavePosThree;

    public static Pose2d leavePos;


    public static VelConstraint cornerIntakeStartVelConstraint;
    public static VelConstraint cornerIntakeEndVelConstraint;
    public static AccelConstraint cornerIntakeEndAccelConstraint;

    public static VelConstraint flowerStartVelConstraint;
    public static VelConstraint flowerEndVelConstraint;
    public static AccelConstraint flowerEndAccelConstraint;

    public static VelConstraint parkVelConstraint;
    public static AccelConstraint parkAccelConstraint;

    public Action madeAuto;
    public void makePoses() {
        // Make Pose2d objects on initialization to be able to be FTC dash tunable

        //startPose = new Pose2d(startX, startY, Math.tRadians(startAngle));
        startPose = Aimer.rightAutoStartPose;

        shootPosOne = new Pose2d(shootPosOneX, shootPosOneY, Math.toRadians(0));

        shootTwoDodgePosOne = new Pose2d(shootTwoDodgePosOneX, shootTwoDodgePosOneY, Math.toRadians(shootTwoDodgePosOneHeading));
        shootPosTwo = new Pose2d(shootPosTwoX, shootPosTwoY, Math.toRadians(0));

        shootPosThree = new Pose2d(shootPosThreeX, shootPosThreeY, Math.toRadians(0));

        shootFourDodgePosOne = new Pose2d(shootFourDodgePosOneX, shootFourDodgePosOneY, Math.toRadians(shootFourDodgePosOneHeading));
        shootPosFour = new Pose2d(shootPosFourX, shootPosFourY, Math.toRadians(180));

        shootPosFive = new Pose2d(shootPosFiveX, shootPosFiveY, Math.toRadians(180));

        cornerIntakeStart = new Pose2d(cornerIntakeStartX, cornerIntakeStartY, Math.toRadians(cornerIntakeStartAngle));
        cornerIntakeEnd = new Pose2d(cornerIntakeEndX, cornerIntakeEndY, Math.toRadians(cornerIntakeEndAngle));

        flowerOneStartPos = new Pose2d(flowerOneStartX, flowerOneStartY, Math.toRadians(180));
        flowerOneEndPos = new Pose2d(flowerOneEndX, flowerOneEndY, Math.toRadians(180));

        flowerTwoDodgePosOne = new Pose2d(flowerTwoDodgePosOneX, flowerTwoDodgePosOneY, Math.toRadians(flowerTwoDodgePosOneHeading));
        flowerTwoStartPos = new Pose2d(flowerTwoStartX, flowerTwoStartY, Math.toRadians(-90));
        flowerTwoEndPos = new Pose2d(flowerTwoEndX, flowerTwoEndY, Math.toRadians(-90));

        teamateIntakePosStart = new Pose2d(teammateIntakeStartX, teammateIntakeStartY, Math.toRadians(90));
        teamateIntakePosEnd = new Pose2d(teammateIntakeEndX, teammateIntakeEndY, Math.toRadians(90));

        toLeavePosOne = new Pose2d(toLeavePosOneX, toLeavePosOneY, Math.toRadians(toLeavePosOneHeading));
        toLeavePosTwo = new Pose2d(toLeavePosTwoX, toLeavePosTwoY, Math.toRadians(toLeavePosTwoHeading));
        toLeavePosThree = new Pose2d(toLeavePosThreeX, toLeavePosThreeY, Math.toRadians(toLeavePosThreeHeading));

        leavePos = new Pose2d(leavePosX, leavePosY, Math.toRadians(180));

        // Vel and Accel constraints
        cornerIntakeStartVelConstraint = new MinVelConstraint(
                Arrays.asList(new TranslationalVelConstraint(cornerIntakeStartTransVelConstraint)));

        cornerIntakeEndVelConstraint = new MinVelConstraint(Arrays.asList(
                new TranslationalVelConstraint(cornerIntakeEndTransVelConstraint),
                new AngularVelConstraint(Math.toRadians(cornerIntakeEndAngularVelConstraint))));

        cornerIntakeEndAccelConstraint = new ProfileAccelConstraint(
                -cornerIntakeEndTransAccelConstraint, cornerIntakeEndTransAccelConstraint);

        flowerStartVelConstraint = new MinVelConstraint(
                Arrays.asList(new TranslationalVelConstraint(flowerStartTransVelConstraint)));

        flowerEndVelConstraint = new MinVelConstraint(Arrays.asList(
                new TranslationalVelConstraint(flowerEndTransVelConstraint),
                new AngularVelConstraint(Math.toRadians(flowerEndAngularVelConstraint))));

        flowerEndAccelConstraint = new ProfileAccelConstraint(
                -flowerEndTransAccelConstraint, flowerEndTransAccelConstraint);

        parkVelConstraint = new MinVelConstraint(
                Arrays.asList(new TranslationalVelConstraint(parkTransVelConstraint),
                        new AngularVelConstraint(Math.toRadians(parkAngularVelConstraint))));

        parkAccelConstraint = new ProfileAccelConstraint(-parkTransAccelConstraint, parkTransAccelConstraint);
    }

    public void makeAuto() {
        drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = drive.actionBuilder(startPose);

        builder = builder
                .stopAndAdd(botActions.startActions(Aimer.Goal.RIGHT))
                .stopAndAdd(botActions.flowerIntakeUp())
                // Shoot number 1 (preload)
                .strafeToSplineHeading(shootPosOne.position, shootPosOne.heading.log())
                .waitSeconds(waitBeforeFirstOuttake)
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Corner intake
                .strafeToSplineHeading(cornerIntakeStart.position, cornerIntakeStart.heading.log(),
                        cornerIntakeStartVelConstraint)
                .strafeToSplineHeading(cornerIntakeEnd.position, cornerIntakeEnd.heading.log(),
                        cornerIntakeEndVelConstraint,
                        cornerIntakeEndAccelConstraint)
                .afterTime(0, botActions.startIntake())
                .stopAndAdd(botActions.runContinuousIntake())

                // shootTwoDodgePosOne
                .strafeToSplineHeading(shootTwoDodgePosOne.position, shootTwoDodgePosOne.heading.log())
                // Shoot number 2
                .strafeToSplineHeading(shootPosTwo.position, shootPosTwo.heading.log())
                .afterTime(0, botActions.setGoal(Aimer.Goal.LEFT))
                .afterTime(0, botActions.actionSetAimlock(true))
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Flower Intake 1
                .strafeToSplineHeading(flowerOneStartPos.position, flowerOneStartPos.heading.log(),
                        flowerStartVelConstraint)
                .afterTime(flowerAfterTimeActionSeconds, botActions.flowerIntakeDown())
                .afterTime(flowerAfterTimeActionSeconds, botActions.startIntake())
                .strafeToSplineHeading(flowerOneEndPos.position, flowerOneEndPos.heading.log(),
                        flowerEndVelConstraint,
                        flowerEndAccelConstraint)
                //.stopAndAdd(botActions.flowerJiggleAction())
                .waitSeconds(flowerWaitSeconds)
                /*
                .strafeToSplineHeading(new Vector2d(flowerOneEndPos.position.x + 2, flowerOneEndPos.position.y), flowerOneEndPos.heading.log(),
                        flowerEndVelConstraint,
                        flowerEndAccelConstraint)
                .waitSeconds(flowerWaitSecondsTwo)
                 */
                .stopAndAdd(botActions.runContinuousIntake())

                // Shoot number 3
                .strafeToSplineHeading(shootPosThree.position, shootPosThree.heading.log())
                .afterTime(0, botActions.actionSetAimlock(true))
                .stopAndAdd(botActions.flowerIntakeUp())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Flower Intake 2
                .strafeToSplineHeading(flowerTwoDodgePosOne.position, flowerTwoDodgePosOne.heading.log())
                .strafeToSplineHeading(flowerTwoStartPos.position, flowerTwoStartPos.heading.log(),
                        flowerStartVelConstraint)
                .afterTime(flowerAfterTimeActionSeconds, botActions.flowerIntakeDown())
                .afterTime(flowerAfterTimeActionSeconds, botActions.startIntake())
                .strafeToSplineHeading(flowerTwoEndPos.position, flowerTwoEndPos.heading.log(),
                        flowerEndVelConstraint,
                        flowerEndAccelConstraint)
                //.stopAndAdd(botActions.flowerJiggleAction())
                .waitSeconds(flowerWaitSeconds)
                /*
                .strafeToSplineHeading(new Vector2d(flowerTwoEndPos.position.x, flowerTwoEndPos.position.y + 2), flowerTwoEndPos.heading.log(),
                        flowerEndVelConstraint,
                        flowerEndAccelConstraint)
                .waitSeconds(flowerWaitSecondsTwo)
                 */
                .stopAndAdd(botActions.runContinuousIntake())

                /* shootFourDodgePosOne: likely very close to flowerTwoDodgePos (but angle + 180) if doing
                    safety shot for 2 tip, do it for right side for 3 tip
                 */
                .strafeToSplineHeading(shootFourDodgePosOne.position, shootFourDodgePosOne.heading.log())
                // Shoot number 4
                .strafeToSplineHeading(shootPosFour.position, shootPosFour.heading.log())
                .afterTime(0, botActions.actionSetAimlock(true))
                .stopAndAdd(botActions.flowerIntakeUp())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                // Teammate Intake
                /*
                .strafeToSplineHeading(teamateIntakePosStart.position, teamateIntakePosStart.heading.log())
                .strafeToSplineHeading(teamateIntakePosEnd.position, teamateIntakePosEnd.heading.log())
                .afterTime(0, botActions.startIntake())
                .stopAndAdd(botActions.runContinuousIntake())
                 */

                // Shoot number 5
                /*
                .strafeToSplineHeading(shootPosFive.position, shootPosFive.heading.log())
                .afterTime(0, botActions.actionSetAimlock(true))
                .stopAndAdd(botActions.actionOuttake(isFarShooting))
                */

                // Park
                .strafeToSplineHeading(toLeavePosOne.position, toLeavePosOne.heading.log())
                .strafeToSplineHeading(toLeavePosTwo.position, toLeavePosTwo.heading.log())
                .strafeToSplineHeading(toLeavePosThree.position, toLeavePosThree.heading.log())
                .strafeToSplineHeading(leavePos.position, leavePos.heading.log(),
                        parkVelConstraint,
                        parkAccelConstraint)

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
            telemetry.addData("Starting on", "Right side");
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
            BotPeriodics.goal = Aimer.Goal.RIGHT;
        }
    }
}
