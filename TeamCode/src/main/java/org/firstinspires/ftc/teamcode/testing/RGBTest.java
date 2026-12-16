package org.firstinspires.ftc.teamcode.testing;
import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@Utility(name = "RGB indicator Test")
public class RGBTest extends LinearOpMode {

    private Servo rgbShootIndicator;
    public static double customColorPos;

    @Override
    public void runOpMode() {

        rgbShootIndicator = hardwareMap.get(Servo.class, "rgb-shoot-indicator");

        GamepadEx g1 = new GamepadEx(gamepad1);
        GamepadEx g2 = new GamepadEx(gamepad2);
        waitForStart();

        while (opModeIsActive()) {
            g1.readButtons();
            g2.readButtons();

            if (g1.wasJustPressed(GamepadKeys.Button.A)) {
                rgbShootIndicator.setPosition(0);
            }

            if (g1.wasJustPressed(GamepadKeys.Button.B)) {
                rgbShootIndicator.setPosition(.33);
            }

            if (g1.wasJustPressed(GamepadKeys.Button.X)) {
                rgbShootIndicator.setPosition(.66);
            }
            if (g1.wasJustPressed(GamepadKeys.Button.Y)) {
                rgbShootIndicator.setPosition(customColorPos);
            }
        }
    }
}
