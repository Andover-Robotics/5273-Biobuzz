package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class TurretInProgress {
    private final SimpleServo servo1;
    private final SimpleServo servo2;
    private double angle = -67.0;
    public static double actualRangeOfMotion = 322.0;
    public static double servoOffset = 173.0;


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

    public void rotate(double angle) {
        double halfRange = actualRangeOfMotion / 2.0; // 161.0 deg for 322.0 deg travel

        // Shortest signed angle from center (0 deg) in [-180, 180]
        double signedError = wrapAngleNegPos180(angle);

        // Clamp to physical travel limits [-161, +161] before normalizing to [0, 1]
        double clampedError = Math.max(-halfRange, Math.min(halfRange, signedError));

        // Map [-halfRange, +halfRange] -> [0.0, 1.0] (center -> 0.5)
        // Flip sign if your servo rotation direction is inverted relative to turret angle
        double servoPos = 0.5 - (clampedError / actualRangeOfMotion);

        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);
        this.angle = clampedError;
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
