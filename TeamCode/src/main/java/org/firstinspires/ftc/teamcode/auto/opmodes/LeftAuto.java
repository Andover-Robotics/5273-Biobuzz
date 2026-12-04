package org.firstinspires.ftc.teamcode.auto.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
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
    public static double startX = 144 - RightAuto.startX;
    public static double startY = RightAuto.startY;
    public static double startAngle = Math.toRadians(90);

    public static double intakingAngle = Math.toRadians(180);

    //row numerations start at 0 for ease
    //array of row y
    public static double[] rowStartY = {RightAuto.rowStartY[0], RightAuto.rowStartY[1], RightAuto.rowStartY[2]};
    public static double[] rowStartX = {144 - RightAuto.rowStartX[0], 144 - RightAuto.rowStartX[1], 144 - RightAuto.rowStartX[2]};
    // array of how far to go forward in each row
    public static double[] rowForwards = RightAuto.rowForwards;

    //shoot pos
    public static double shootY = RightAuto.shootY;
    public static double shootX = 144 - RightAuto.shootX;

    public static double cornerIntakeStartX = 144 - RightAuto.cornerIntakeStartX;
    public static double cornerIntakeStartY = RightAuto.cornerIntakeStartY;
    public static double cornerIntakeStartAngle = RightAuto.cornerIntakeStartAngle;

    public static double cornerIntakeEndX = 144 - RightAuto.cornerIntakeEndX;
    public static double cornerIntakeEndY = RightAuto.cornerIntakeEndY;
    public static double cornerIntakeEndAngle = RightAuto.cornerIntakeEndAngle;

    public static Pose2d cornerIntakeStart = new Pose2d(cornerIntakeStartX, cornerIntakeStartY, cornerIntakeStartAngle);
    public static Pose2d cornerIntakeEnd = new Pose2d(cornerIntakeEndX, cornerIntakeEndY, cornerIntakeEndAngle);

    public static double secondShootRowOffsetX = -RightAuto.secondShootRowOffsetX;
    public static double secondShootRowOffsetY = RightAuto.secondShootRowOffsetY;
    public static double gateShootOffsetX = -RightAuto.gateShootOffsetX;
    public static double gateShootOffsetY = RightAuto.gateShootOffsetY;

    public static double gatePoseStartY = RightAuto.gatePoseStartY;
    public static double gatePoseStartX = 144 - RightAuto.gatePoseStartX;
    public static double gatePoseEndY = RightAuto.gatePoseEndY;
    public static double gatePoseEndX = 144 - RightAuto.gatePoseEndX;

    public static double gatePoseOverflowAngle = 180 - CloseFifteenBlueGateIntake.gatePoseOverflowAngle;
    public static double gatePoseOverflowY = RightAuto.gatePoseOverflowY;
    public static double gatePoseOverflowX = 144 - RightAuto.gatePoseOverflowX;

    public static double gate2YOffset = 0.5;


    public static double gateAngle = 180 - RightAuto.gateAngle;

    public static Pose2d startPose = new Pose2d(startX, startY, startAngle);

    // Not necessary, can go directly from shooting pos
    public static Pose2d rowZeroStart = new Pose2d(rowStartX[0], rowStartY[0], intakingAngle);
    public static Pose2d rowOneStart = new Pose2d(rowStartX[1], rowStartY[1], intakingAngle);
    public static Pose2d rowTwoStart = new Pose2d(rowStartX[2], rowStartY[2], intakingAngle);

    //end poses based on rowForwards: +x for red, -x for blue
    public static Pose2d rowZeroEnd = new Pose2d(rowStartX[0] - rowForwards[0], rowStartY[0], intakingAngle);
    public static Pose2d rowOneEnd = new Pose2d(rowStartX[1] - rowForwards[1], rowStartY[1], intakingAngle);
    public static Pose2d rowTwoEnd = new Pose2d(rowStartX[2] - rowForwards[2], rowStartY[2], intakingAngle);

    public static Pose2d gatePoseStart = new Pose2d(gatePoseStartX, gatePoseStartY, Math.toRadians(gateAngle));
    public static Pose2d gatePoseEnd = new Pose2d(gatePoseEndX, gatePoseEndY, Math.toRadians(gateAngle));

    public static Pose2d gatePoseOverflow = new Pose2d(gatePoseOverflowX, gatePoseOverflowY, Math.toRadians(gatePoseOverflowAngle));

    public static Pose2d shootPos = new Pose2d(shootX, shootY, Math.toRadians(180));
    public static Pose2d leavePos = new Pose2d(144 - RightAuto.leavePos.position.x, RightAuto.leavePos.position.y, Math.toRadians(180));

    public static double gateWaitSeconds = RightAuto.gateWaitSeconds;
    public static double gateOverflowWaitSeconds = RightAuto.gateWaitSeconds;

    public Action madeAuto;

    public void makeAuto() {
        drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = drive.actionBuilder(startPose);

        builder = builder
                // preload
                .stopAndAdd(botActions.startActions(Aimer.Goal.LEFT))
                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(shootPos.position, shootPos.heading.log())
                .stopAndAdd(botActions.actionOuttake(isFarShooting))

                .stopAndAdd(botActions.startIntake())
                .strafeToSplineHeading(cornerIntakeStart.position, cornerIntakeStart.heading)
                .strafeToSplineHeading(cornerIntakeEnd.position, cornerIntakeEnd.heading)
                .stopAndAdd(botActions.runContinuousIntake())

                .stopAndAdd(botActions.actionSetAimlock(true))
                .strafeToSplineHeading(new Vector2d(shootPos.position.x, shootPos.position.y), shootPos.heading.log())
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
        hardware = new Hardware(hardwareMap, telemetry, startPose, false);
        drive = hardware.mecanumDrive;
        botActions = new BotActions(hardware, telemetry, this);

        while (opModeInInit() && !isStarted() && !isStopRequested()) {
            //temporarily
            telemetry.addData("Starting on", "Left side");
            telemetry.addData("yo is the auto bilt gng", madeAuto != null);

            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) return;

        if (madeAuto == null) makeAuto();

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
