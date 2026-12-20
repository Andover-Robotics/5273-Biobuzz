package org.firstinspires.ftc.teamcode.subsystems;

import static androidx.core.math.MathUtils.clamp;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.subsystems.Utils.BotVoltage;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
@Config
public class Intake {
    private final BotVoltage botVoltage;

    // Should be lowest voltage that you would get in a match (scale higher voltages down to match RPMs when low voltage at INTAKE_POWER_OUTTAKING)
    public static double lowestGameVoltage = 11.9;
    private double currentVoltage = 13.3;

    public static double SLOW_MULTIPLIER = 0.15;
    public static double SLOW_MULTIPLIER_AUTO = 0.15;

    public static double INTAKE_POWER_INTAKING = 1.0;
    public static double INTAKE_POWER_OUTTAKING = 0.7;

    public static double INTAKING_POWER_AUTO = 1;

    public static double flowerIntakeUpPos = 0.9367;
    public static double flowerIntakeDownPos = 0.60055;
    public static double flowerIntakeJigglePos = flowerIntakeDownPos + 0.05;

    public static boolean flowerIntakeIsDown = false;

    private MotorEx intakeMotor;
    private SimpleServo flowerIntake;

    public Intake(HardwareMap hardwareMap, BotVoltage botVoltage)
    {
        this.botVoltage = botVoltage;
        intakeMotor = new MotorEx(hardwareMap, "intake");
        intakeMotor.setInverted(true);

        flowerIntake = new SimpleServo(hardwareMap, "flowerIntake", 0, 360);
    }
    public void stop()
    {
        intakeMotor.stopMotor();
    }
    public void run()
    {
        intakeMotor.set(INTAKE_POWER_INTAKING);
    }
    public void run(boolean runOuttakingIntakePower)
    {
        if (runOuttakingIntakePower) {
            double v = botVoltage.getVoltage();
            if (!Double.isNaN(v) && v > 1.0) {
                currentVoltage = v;
            }

            double voltageScale = clamp(lowestGameVoltage / currentVoltage, 0.5, 1.0);
            intakeMotor.set(INTAKE_POWER_OUTTAKING * voltageScale);
        }
        else {
            run();
        }
    }
    public void runIntakeAuto()
    {
        intakeMotor.set(INTAKING_POWER_AUTO);
    }
    public void runSlow() {
        intakeMotor.set(INTAKE_POWER_INTAKING * SLOW_MULTIPLIER);
    }

    // For Far auto
    public void runSlowForAuto() {
        intakeMotor.set(INTAKE_POWER_INTAKING * SLOW_MULTIPLIER_AUTO);
    }

    public void runBackwards()
    {
        intakeMotor.set(-INTAKE_POWER_INTAKING);
    }
    public void runBackwardsSlow() {
        intakeMotor.set(-INTAKE_POWER_INTAKING * SLOW_MULTIPLIER);
    }
    public void setPower(double newPower)
    {
        intakeMotor.set(newPower);
    }
    public double getPower()
    {
        return intakeMotor.get();
    }
    public double getCurrentAmps() {
        return intakeMotor.motorEx.getCurrent(CurrentUnit.AMPS);
    }

    // Flower intake
    public void setFlowerIntakeDown()
    {
        flowerIntake.setPosition(flowerIntakeDownPos);
    }

    public void setFlowerIntakeJigglePos() {
        flowerIntake.setPosition(flowerIntakeJigglePos);
        flowerIntakeIsDown = true;
    }

    public void setFlowerIntakeUp() {
        flowerIntake.setPosition(flowerIntakeUpPos);
        flowerIntakeIsDown = false;

    }

}
