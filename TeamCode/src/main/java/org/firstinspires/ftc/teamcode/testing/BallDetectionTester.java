package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.limelight.BallDetection;

@Utility(name="Ball detection tester")
public class BallDetectionTester extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        BallDetection d = new BallDetection(hardwareMap);
        waitForStart();

        while (opModeIsActive()) {
            double[] detection = d.getDetection();
            if (detection == null) telemetry.addData("output","none");
            else telemetry.addData("output", detection[0] + " " + detection[1]);
            telemetry.update();
        }
    }
}
