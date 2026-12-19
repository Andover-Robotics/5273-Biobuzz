package org.firstinspires.ftc.teamcode.auto.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.utils.BotActions;
import org.firstinspires.ftc.teamcode.auto.utils.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.teleop.Bot;
import org.firstinspires.ftc.teamcode.teleop.BotPeriodics;
import org.firstinspires.ftc.teamcode.teleop.MainTeleop;

@Config
@Autonomous(name = "Park Auto (Goes Forward)", group = "Autonomous")
public class ParkAuto extends LinearOpMode {
    private Hardware hardware;
    private MecanumDrive drive;

    //USE SAME LOCALIZATION STYLE AS AIMER (90 degrees faces the goals, 0 degs faces side with red goal, 180 degs faces side with blue goal, +y is towards goals)
    public static double startX = 60;
    public static double startY = 7;
    public static double startAngle = Math.toRadians(180);
    
    public static double leavePosX = 18;
    public static double leavePosY = 7;

    public static double secondsBeforePark = 0;

    public static Pose2d startPose = new Pose2d(startX, startY, startAngle);
    public static Pose2d leavePos;

    public Action madeAuto;

    public void makePoses() {
        // Make Pose2d objects on initialization to be able to be FTC dash tunable

        startPose = new Pose2d(startX, startY, startAngle);
        leavePos = new Pose2d(leavePosX, leavePosY, Math.toRadians(180));
    }

    public void makeAuto() {
        drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = drive.actionBuilder(startPose);

        builder = builder

                .waitSeconds(secondsBeforePark)
                .strafeToSplineHeading(leavePos.position, leavePos.heading.log()) 

        ;
        madeAuto = builder.build();
    }

    public void runOpMode() throws InterruptedException {
        makePoses();

        hardware = new Hardware(hardwareMap, telemetry, startPose, false);
        drive = hardware.mecanumDrive;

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
