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
import org.firstinspires.ftc.teamcode.subsystems.limelight.AprilTag;
import org.firstinspires.ftc.teamcode.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.subsystems.Storage;

@Config
@Utility(name = "TurretZeroFinder")
public class TurretZeroFinder extends LinearOpMode {
    private Movement movement;
    private MecanumDrive drive;
    private Turret turret;

    public static boolean isFarShooting = false;

    private boolean drivetrainAim = false;
    private boolean continuousAprilTagLock = false;
    private boolean fieldCentric = false;


    private long turretVal = -67;
    private long lastTick = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        movement = new Movement(hardwareMap, drive.localizer);
        turret = new Turret(hardwareMap);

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
        drive.updatePoseEstimate();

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


        if (g1.wasJustPressed(GamepadKeys.Button.A)) {
            turret.setServos(0);
            turretVal = 0;
        }

        if (g1.wasJustPressed(GamepadKeys.Button.B)) {
            turret.setServos(Turret.actualRangeOfMotion * Turret.gearRatio);
            turretVal = 1;
        }

        telemetry.addData("x", drive.localizer.getPose().position.x);
        telemetry.addData("y", drive.localizer.getPose().position.y);
        telemetry.addData("Turret at:", turretVal);
        telemetry.addLine("at 1, deadzone will wrap clockwise, at 0, deadzone will wrap counterclockwise");
        telemetry.addData("heading (deg)", Math.toDegrees(drive.localizer.getPose().heading.log()));
        telemetry.update();
    }
}
