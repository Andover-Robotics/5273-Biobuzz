package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.camera.Limelight;

@Utility(name="Ball detection tester")
public class BallDetectionTester extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Limelight d = new Limelight(hardwareMap, true);
        waitForStart();

        while (opModeIsActive()) {
            d.update();
            telemetry.addData("tip status", d.status().toString());
            telemetry.addData("tip height", d.getHeight());
            telemetry.addData("balls detected", d.getBallCount());
            telemetry.update();
        }
    }
}
