package org.firstinspires.ftc.teamcode.subsystems.Utils;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * System Voltage
 * So that system only needs to make one voltage hardware read per tick
 */

@Config
public class BotVoltage {
    private final VoltageSensor voltageSensor;
    private double currentVoltage = 13.3;

    public BotVoltage(HardwareMap hardwareMap) {
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        // voltageSensor = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    public void readVoltage() {
        if (voltageSensor != null) {
            currentVoltage = voltageSensor.getVoltage();
        }
    }

    public double getVoltage() {
        return currentVoltage;
    }
}
