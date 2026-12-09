package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;


@Config
@TeleOp(name = "Turret Incrementer", group = "Testing")
public class TurretIncrementer extends LinearOpMode {
    private static double INCREMENT_DEGREES = 5.0;
    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap);
        GamepadEx gamepad = new GamepadEx(gamepad1);
        double targetAngle = 0.0;
        turret.initialize();
        waitForStart();
        while (opModeIsActive()) {
            gamepad.readButtons();
            double minAngle = 180 + turret.getServoOffset()-turret.getActualRangeOfMotion();
            double maxAngle = 180 + turret.getServoOffset();
            if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                targetAngle = Math.min(maxAngle, targetAngle + INCREMENT_DEGREES);
                turret.rotate(targetAngle);
            } else if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                targetAngle = Math.max(minAngle, targetAngle - INCREMENT_DEGREES);
                turret.rotate(targetAngle);
            }
            telemetry.addData("target", "%.1f degrees", targetAngle);
            telemetry.addData("current increment", "%.1f degrees", INCREMENT_DEGREES);
            telemetry.addData("sigma controls", "right: increase,left: decrease");
            telemetry.update();
        }
    }
}
