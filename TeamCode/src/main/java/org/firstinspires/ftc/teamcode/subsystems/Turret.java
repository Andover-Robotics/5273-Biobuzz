package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class Turret {
    private final SimpleServo servo1;
    private final SimpleServo servo2;
    private double angle = -67.0;
    public static double actualRangeOfMotion = 350.0; // adjust until accurate when turning in place
    public static double servoOffset = 40.0; // Try to minimize, nonzero shifts wrap around zone

    public static double gearRatio = 1.0; 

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

    public void rotate(double targetAngle) {

        /*
         Diagram for one-to-one gear ratios (gearRatio = 1):
                  0.5
                1.0 0.0
         when angle is 0 degrees + servoOffset, servo sets to 0.5
         when angle is turretRange / 2, servo sets to 0.0
         when angle is -turretRange / 2, servo sets to 1.0
        */

        double halfServoRange = actualRangeOfMotion / 2.0;

        // Convert turret angle to servo angle
        double targetServoAngle = targetAngle / gearRatio;

        // Shift the servo's coordinate system
        double adjustedAngle = targetServoAngle + servoOffset;

        // Wrap the adjusted angle into the servo's available range
        adjustedAngle = ((adjustedAngle + halfServoRange)
                % actualRangeOfMotion + actualRangeOfMotion)
                % actualRangeOfMotion - halfServoRange;

        // Convert to servo position
        double servoPos = 0.5 - (adjustedAngle / actualRangeOfMotion);

        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);

        this.angle = targetAngle;
    }

    /* Old bad one that only is good with deadzone on the back
    public void rotate(double targetAngle) {


      // Diagram for one-to-one gear ratios (gearRatio = 1):
      //          0.5
      //        1.0 0.0
      // when angle is 0 degrees + servoOffset, servo sets to 0.5
      // when angle is turretRange / 2, servo sets to 0.0
      // when angle is -turretRange / 2, servo sets to 1.0
      //

        double halfServoRange = actualRangeOfMotion / 2.0;

        double targetServoAngle =  targetAngle / gearRatio;
        double adjustedAngle = targetServoAngle + servoOffset;

        // physical limits, Axons already clamp when outside of 0 to 1, but just a precaution and for accuracy
        double clampedServoAngle = Math.max(
            -halfServoRange,
            Math.min(halfServoRange, adjustedAngle)
        );

        // turret angle to servo position
        double servoPos = 0.5 - (clampedServoAngle / actualRangeOfMotion);

        servo1.setPosition(servoPos);
        servo2.setPosition(servoPos);

        // excluding calibration offset
        this.angle = (clampedServoAngle - servoOffset) * gearRatio;
    }
    */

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
