package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.roadrunner.miscRR.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;

@TeleOp(name = "AA_MainTeleOp", group = "AA_main")
public class MainTeleop extends LinearOpMode {

    public static Pose2d startPose = new Pose2d(Aimer.fieldSize, 0, Math.toRadians(90));

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        MecanumDrive drive = new MecanumDrive(hardwareMap,startPose);
        Bot bot = new Bot(hardwareMap, telemetry, drive.localizer, gamepad1, gamepad2,false, false);
        bot.teleopInit();
        waitForStart();
        bot.teleopStart();
        boolean isFarShooting = false;
        while (opModeIsActive() && !isStopRequested()) {
            bot.teleopTick(isFarShooting);
        }
    }
}
