package org.firstinspires.ftc.teamcode.subsystems;

import static androidx.core.math.MathUtils.clamp;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Utils.BotVoltage;

/**
 * POWER mode  → set(x) sets power 0–1
 * RPM mode    → set(x) sets RPM target and uses PIDF control
 */

@Config
public class Outtake {

    public enum Mode {
        POWER,
        RPM
    }

    private final MotorEx shooter;
    private final MotorEx shooter2;
    // FTCLib PID controller (P, I, D only)
    private final PIDController controller;
    private final BotVoltage botVoltage;

    // True when tuning
    public static boolean disableVoltageComp = false;

    public static double nominalVoltage = 13.3; // Voltage at which f was tuned
    private double currentVoltage = nominalVoltage;

    // Dashboard-tunable gains
    public static double p = 0.0055;
    public static double i = 0.000;
    public static double d = 0.0;
    public static double f = 0.000195;   // 1 / maxrpm and then tuned

    /*
    public static double p = 0.00038;
    public static double i = 0.0013;
    public static double d = 0.0;
    public static double f = 0.000206;   // 1 / maxrpm and then tuned
     */

    // Mode + state
    public Mode mode;
    private double motorPower = 0.0;
    public static double targetRPM = 3300.0; // without seeing any tags
    private double measuredRPM = 0.0;

    public static double IDLE_RPM = 2500;

    public static double rangeThresholdMinToRunIdle = 52;
    public static double rangeThresholdMaxToRunIdle = 76;

    private final double TPR = 28.0;   // encoder ticks per rotation

    public static double spinupMaxTime = 2750; // ms
    private long inRangeStartTime = -1;
    private long spinupStartTime = -1;
    public static double OUTTAKE_DEFAULT_RPM = 3050.0;
    public static double MULTIPLIER_FOR_BAD_REGRESSION = 1.0;

    private static final double[][] LUT_DATA_CLOSE = {
            // add offsets, subtract for everything you add from targetPoseForAimLeftX
            {54.3, 2800},
            {55.0, 2900},
            {56.0, 2920},
            {57.00, 2940},
            {58.00, 2950},
            {59.00, 2960},
            {60.00, 2970},
            {61.00, 3030},
            {62.00, 3060},
            {63.00, 3065},
            {64.00, 3080},
            {65.00, 3090},
            {66.00, 3120}, // 3 ball
            {67.00, 3170}, // 2 ball
            {68.00, 3210}, // ye
    };

    private static final double[][] LUT_DATA_FAR = {
            {123.22, 4080},
            {125.21, 4100},
            {127.06, 4130},
            {129.16, 4150},
            {131.23, 4190},
            {133.24, 4220},
            {135.04, 4240},
            {137.15, 4265},
            {139.06, 4310},
            {141.02, 4370},
            {143.26, 4420},
            {145.26, 4480},
            {147.24, 4550},
            {149.19, 4610},
            {151.35, 4690},
            {153.26, 4820}
    };

    private static final double[][] LUT_DATA_REDUCED = {
            {44.82, 2810},
            {58.17, 2900},
            {70.02, 3095},
            {80.07, 3280},
            {100.00, 3750}
    };


    private static final double[][] LUT_DATA_FLIGHTIME = {
        // Flight time is from shoot function activation to hitting the goal
        // {[target RPM, Flight Time]}
    };

    public Outtake(HardwareMap hardwareMap, BotVoltage botVoltage, Mode mode) {
        this.botVoltage = botVoltage;

        shooter = new MotorEx(hardwareMap, "outtake-1");
        shooter.setInverted(false);
        shooter2 = new MotorEx(hardwareMap, "outtake-2");
        shooter2.setInverted(false); // messed up polarity


        this.mode = mode;
        controller = new PIDController(p, i, d);
    }

    public void stop() {
        shooter.stopMotor();
        shooter2.stopMotor();
        motorPower = 0.0;
        targetRPM = 0.0;
        spinupStartTime = -1;
        inRangeStartTime = -1;
    }

    /** Unified setter */
    public void set(double x) {
        if (mode == Mode.POWER) {
            motorPower = clamp(x, 0.0, 1.0);
        } else {
            if (Math.abs(x - targetRPM) > 25) {
                spinupStartTime = -1;
                inRangeStartTime = -1;
            }
            targetRPM = x;
        }
    }


    public double getMeasuredRPM() { return measuredRPM; }
    public double getTargetRPM() { return targetRPM; }
    public double getPower() { return motorPower; }

    public void periodic() {
        // Update current RPM from motor encoder
        measuredRPM = -shooter.getVelocity() / TPR * 60.0;

        double v = botVoltage.getVoltage();
        if (!Double.isNaN(v) && v > 1.0) {
            currentVoltage = v;
        }

        if (mode == Mode.POWER) {
            // Open-loop mode
            shooter.set(motorPower);
            shooter2.set(motorPower);
            return;
        }

        // Update PID gains live from dashboard
        controller.setPID(p, i, d);

        // Scale feedforward for battery voltage so high f holds RPM without high p
        double voltageScale;
        if (!disableVoltageComp) {
            voltageScale = clamp(nominalVoltage / currentVoltage, 0.75, 1.35);
        }
        else {
            voltageScale = 1;
        }

        double ff = (targetRPM * f) * voltageScale;

        double pid = controller.calculate(measuredRPM, targetRPM);

        // Constrain power
        motorPower = clamp(pid + ff, -1.0, 1.0);

        shooter.set(-motorPower);
        shooter2.set(motorPower);
    }

    private double quarticRegressionRPM(double range) {
        return range * (range * (range * (range * -0.000297337 + 0.0958661) - 11.09971) + 562.06918) - 6981.95351;
    }

    //horners form for some reason
    private double cubicRegressionRPM(double range) {
        return range * (range * (range * -0.0024059 + 0.70381) - 45.76105) + 3660.57931;
    }
    private double linearInterpolation(double range, double[][] data) {
        double sum = 0;
        for (int i = 0; i < data.length - 1; i++) {
            double min = i == 0 ? Double.MIN_VALUE : data[i][0];
            double max = i == data.length - 2 ? Double.MAX_VALUE : data[i + 1][0];
            if (range >= min && range < max) sum +=
                    (range - data[i][0]) / (data[i + 1][0] - data[i][0]) *
                            (data[i + 1][1] - data[i][1]) + data[i][1];
        }
        return sum;
    }

    private double linearInterpolationRegressionRPM(double range) {
        return linearInterpolation(range, LUT_DATA_CLOSE);
    }

    private double linearInterpolationCloseRegressionReducedRPM(double range) {
        return linearInterpolation(range, LUT_DATA_REDUCED);
    }

    public double getRegressionRPM(double range)
    {
        if (Double.isNaN(range) || range <= 0) {
            return OUTTAKE_DEFAULT_RPM * MULTIPLIER_FOR_BAD_REGRESSION;
        }

        if (range >= rangeThresholdMaxToRunIdle || range <= rangeThresholdMinToRunIdle) {
            return IDLE_RPM * MULTIPLIER_FOR_BAD_REGRESSION;
        }

        return linearInterpolationRegressionRPM(range) * MULTIPLIER_FOR_BAD_REGRESSION;
    }

    // Within the range and has been in range for spinupInRangeMinTime
    public boolean inRange(double tolerance, double spinupInRangeMinTime) {
        long currentTime = System.currentTimeMillis();
        if (spinupStartTime == -1)
        {
            spinupStartTime = currentTime;
        }

        boolean withinTolerance = Math.abs(measuredRPM - targetRPM) <= tolerance;

        if (withinTolerance)
        {
            if (inRangeStartTime == -1)
                inRangeStartTime = currentTime;
        }
        else
        {
            inRangeStartTime = -1;
        }

        boolean inRangeLongEnough = inRangeStartTime >= 0 && (currentTime - inRangeStartTime) >= spinupInRangeMinTime;
        boolean spunPastMaxTime = (currentTime - spinupStartTime) >= spinupMaxTime;

        if (inRangeLongEnough || spunPastMaxTime)
        {
            spinupStartTime = -1;
            inRangeStartTime = -1;
            return true;
        }

        return false;
    }

    // Use the mesured RPM right before firing for LUT to calculate flight time
    public double linearInterpolationFlightTime(double targetRpmBeforeFire) {
        if (Double.isNaN(targetRpmBeforeFire) || targetRpmBeforeFire <= 0) {
            return 0;
        }
        return linearInterpolation(targetRpmBeforeFire, LUT_DATA_FLIGHTIME);
    }

}
