package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class TurretInProgress {
    private final SimpleServo servo1;
    private final SimpleServo servo2;
    private double angle = -67.0;
    public static double actualRangeOfMotion = 322.0; // adjust until accurate when turning in place
    public static double servoOffset = -10.0; // Try to minimize, nonzero shifts wrap around zone


    public TurretInProgress(HardwareMap hardwareMap) {
        servo1 = new SimpleServo(hardwareMap, "turretServo1", 0, 360);
        servo2 = new SimpleServo(hardwareMap, "turretServo2", 0, 360);
    }

    public double getCurrentAngle() {
        return angle;
    }

    public void initialize() {
        rotate(0.0);
    }

    public void rotate(double targetAngle) {

        /*        0.5
                1.0 0.0
         when angle is 0 degrees + servoOffset, servo sets to 0.5
         when angle is actualRangeOfMotion / 2, servo sets to 0.0
         when angle is -actualRangeOfMotion / 2, servo sets to 1.0

         The spot where the turret needs to do a 360 is in the back
        */

        double halfRange = actualRangeOfMotion / 2.0;

        double adjustedAngle = targetAngle + servoOffset;

        //physical limits
        double clampedAngle = Math.max(
            -halfRange,
            Math.min(halfRange, adjustedAngle)
        );

        // turret angle to servo position
        double servoPos =
            0.5 - (clampedAngle / actualRangeOfMotion);

        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);

        // excluding calibration offset
        this.angle = clampedAngle - servoOffset;
    }

    private double wrapAngle360(double angle) {
        return ((angle%360)+360)%360;
    }
    private double wrapAngleNegPos180(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }


    public void setServos(double angle) {
        servo1.setPosition(angle / actualRangeOfMotion);
        servo2.setPosition(angle / actualRangeOfMotion);
    }

    public double getServoOffset() {
        return servoOffset;
    }

    public double getActualRangeOfMotion() {
        return actualRangeOfMotion;
    }

    // used for testing
    public void setServo1(double angle) {
        servo1.setPosition(angle / actualRangeOfMotion);
    }
    public void setServo2(double angle) {
        servo2.setPosition(angle / actualRangeOfMotion);
    }
}
