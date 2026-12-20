package org.firstinspires.ftc.teamcode.subsystems;

import static androidx.core.math.MathUtils.clamp;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.Utils.BotVoltage;

@Config
public class Storage {
    private final MotorEx transfer;
    private final SimpleServo gate;
    private final Intake intake;
    private final BotVoltage botVoltage;

    // Should be lowest voltage that you would get in a match (scale higher voltages down to match RPMs when low voltage at TRANSFER_POWER_OUTTAKING)
    public static double lowestGameVoltage = 11.9;
    private double currentVoltage = 13.3;

    public static double gateClosedPos = 0.42;
    public static double gateOpenPos = 0.27;
    public static double TRANSFER_POWER_INTAKING = 0.85;
    public static double TRANSFER_POWER_OUTTAKING = 0.7;
    public static double fullDurationThreshold = 300; // ms
    public static double fiveDurationThreshold = 200; // ms
    public static double fullCurrentThresholdAmps = 11.25;
    public static double fiveBallCurrentThresholdAmps = 13.67; // tune this
    private ElapsedTime fullDurationTimer;
    private ElapsedTime fiveBallsDurationTimer;
    private double current = 0; // amps

    private static boolean gateOpen = false;
    public Storage (HardwareMap hardwareMap, Intake intake, BotVoltage botVoltage){
        this.botVoltage = botVoltage;

        transfer = new MotorEx(hardwareMap, "transfer");
        gate = new SimpleServo(hardwareMap, "gate", 0, 360);
        fullDurationTimer = new ElapsedTime();
        fiveBallsDurationTimer = new ElapsedTime();
        this.intake = intake;
    }
    public void openGate()
    {
        gate.setPosition(gateOpenPos);
        gateOpen = true;
    }
    public void closeGate() {
        gate.setPosition(gateClosedPos);
        gateOpen = false;

    }

    public void runTransfer() {
        transfer.set(TRANSFER_POWER_INTAKING);
    }

    public void runTransfer(boolean runOuttakingTransferPower) {
        if (runOuttakingTransferPower) {
            double v = botVoltage.getVoltage();
            if (!Double.isNaN(v) && v > 1.0) {
                currentVoltage = v;
            }

            double voltageScale = clamp(lowestGameVoltage / currentVoltage, 0.5, 1.0);
            transfer.set(TRANSFER_POWER_OUTTAKING * voltageScale);
        }
        else {
            runTransfer();
        }
    }

    public void stopTransfer() {
        transfer.stopMotor();
    }

    public void runTransferBackwards() {
        transfer.set(-TRANSFER_POWER_INTAKING);
    }

    public double getIntakeCurrent() {
        return intake.getCurrentAmps();
    }

    public double getTransferCurrent() {
        return transfer.motorEx.getCurrent(CurrentUnit.AMPS);

    }

    public double getPower() {
        return transfer.get();
    }

    public double getCurrent() {
        return current;
    }

    public void stopCurrentSensing() {
        current = 0;
        resetFullTimer();
        resetFiveBallTimer();
    }

    public void resetFullTimer() {
            fullDurationTimer.reset();
    }
    
    public void resetFiveBallTimer() {
            fiveBallsDurationTimer.reset();
    }

    public void updateForIfFull() {
        current = getIntakeCurrent() + getTransferCurrent();
        if (!(current >= fullCurrentThresholdAmps)) {
            resetFullTimer();
        }

        if (!(current >= fiveBallCurrentThresholdAmps)) {
            resetFiveBallTimer();
        }
    }

    public boolean isFull() {
        return current >= fullCurrentThresholdAmps && fullDurationTimer.milliseconds() >= fullDurationThreshold;
    }

    public boolean hasFive() {
        return current >= fiveBallCurrentThresholdAmps && fiveBallsDurationTimer.milliseconds() >= fiveDurationThreshold;
    }
}
