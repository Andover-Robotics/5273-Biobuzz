package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class Turret {
    private final SimpleServo servo1;
    private final SimpleServo servo2;
    private double angle = -67.0;
    public static double actualRangeOfMotion = 325.0; // adjust until accurate when turning in place
    public static double servoOffset = 55.5;
    public static double gearRatio = 1.0; 

    public static double wrapAroundBufferForIndicator = 0.05067;
    public static double wrapAroundBuffer = 0.01; // above 0 and under 1 where turret is stationary due to servo range of motion

    public Turret(HardwareMap hardwareMap) {
        servo1 = new SimpleServo(hardwareMap, "turretServo1", 0, 360);
        servo2 = new SimpleServo(hardwareMap, "turretServo2", 0, 360);
    }

    public double getCurrentAngle() {
        return angle;
    }

    public void initialize() {
        rotate(0.0);
    }

    public boolean inWrapAroundZone() {
        double servoPos = servo1.getPosition();

        return servoPos <= wrapAroundBuffer || servoPos >= 1.0 - wrapAroundBuffer;
    }

    public boolean closeToWrapAroundZone() {
        double servoPos = servo1.getPosition();

        return servoPos <= wrapAroundBufferForIndicator || servoPos >= 1.0 - wrapAroundBufferForIndicator;
    }

    public void rotate(double targetAngle) {
        /*
        Diagram for one-to-one gear ratios (gearRatio = 1):
                  0.5
                1.0 0.0
        when angle is 0 degrees + servoOffset, servo sets to 0.5
        when angle is -turretRange / 2 (-175), servo sets to 0.0
        when angle is +turretRange / 2 (+175), servo sets to 1.0
        */

        double halfRange = actualRangeOfMotion / 2.0;

        // Wrap targetAngle into [-180, 180]
        double wrappedInput = (((targetAngle + 180.0) % 360.0) + 360.0) % 360.0 - 180.0;
        if (wrappedInput == -180.0 && targetAngle > 0) {
            wrappedInput = 180.0;
        }

        double adjustedAngle = (wrappedInput / gearRatio) + servoOffset;

        double maxWrappedAdjusted = 180.0 / gearRatio;
        double fullWrappedAdjusted = 360.0 / gearRatio;
        adjustedAngle = (((adjustedAngle + maxWrappedAdjusted) % fullWrappedAdjusted) + fullWrappedAdjusted) % fullWrappedAdjusted - maxWrappedAdjusted;
        if (adjustedAngle == -maxWrappedAdjusted && ((wrappedInput / gearRatio) + servoOffset) > 0) {
            adjustedAngle = maxWrappedAdjusted;
        }

        double servoPos;
        if (adjustedAngle <= -halfRange) {
            // Hold 0.0 at or below -halfRange (-175 down to -180 when offset is 0)
            servoPos = 1.0;
        } else if (adjustedAngle >= halfRange) {
            // Hold 1.0 at or above +halfRange (+175 up to +180 when offset is 0)
            servoPos = 0.0;
        } else {
            // Linearly map (-halfRange, +halfRange) -> (0.0, 1.0)
            servoPos = 0.5 - (adjustedAngle / actualRangeOfMotion);
        }

        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);

        this.angle = wrappedInput;
    }

    /* Not good
    private double wrapAngle360(double angle) {
        return ((angle % 360) + 360) % 360;
    }
    private double wrapAngleNegPos180(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }
    */

    public void setServos(double angle) {
        double servoPos = (angle / gearRatio) / actualRangeOfMotion;
        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);
    }

    // Testing
    public double getPosition() {
        return servo1.getPosition();
    }

    public double getServoOffset() {
        return servoOffset;
    }

    public double getActualRangeOfMotion() {
        return actualRangeOfMotion;
    }

    // used for testing
    public void setServo1(double angle) {
        servo1.setPosition((angle / gearRatio) / actualRangeOfMotion);
    }
    public void setServo2(double angle) {
        servo2.setPosition((angle / gearRatio) / actualRangeOfMotion);
    }
}
