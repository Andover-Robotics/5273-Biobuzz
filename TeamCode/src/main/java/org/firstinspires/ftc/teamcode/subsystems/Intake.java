package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
@Config
public class Intake {
    public static double SLOW_MULTIPLIER = 0.20;
    public static double SLOW_MULTIPLIER_AUTO = 0.35;

    public static double INTAKE_POWER_INTAKING = 0.85;
    public static double INTAKE_POWER_OUTTAKING = 0.75;

    public static double INTAKING_POWER_AUTO = 1;

    public static double flowerIntakeUpPos = 0.8378;
    public static double flowerIntakeDownPos = 0.48;

    public static boolean flowerIntakeIsDown = false;

    private MotorEx intakeMotor;
    private SimpleServo flowerIntake;

    public Intake(HardwareMap hardwareMap)
    {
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
            intakeMotor.set(INTAKE_POWER_OUTTAKING);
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
        flowerIntakeIsDown = true;
    }

    public void setFlowerIntakeUp() {
        flowerIntake.setPosition(flowerIntakeUpPos);
        flowerIntakeIsDown = false;

    }

}

//this is js a comment it shouldn't mess anything up righT
