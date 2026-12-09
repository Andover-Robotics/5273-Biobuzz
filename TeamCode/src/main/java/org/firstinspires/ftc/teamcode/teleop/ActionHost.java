package org.firstinspires.ftc.teamcode.teleop;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

public class ActionHost {
    protected Action currentActionOne;
    protected Action currentActionTwo;

    // Use for Fire
    public void startActionOne(Action action) {
        currentActionOne = action;
    }

    // Use for Eject
    public void startActionTwo(Action action) {
        currentActionTwo = action;
    }

    public void abortActionOne() {
        currentActionOne = null;
    }

    public void abortActionTwo() {
        currentActionTwo = null;
    }

    public boolean isActionOneRunning() {
        return currentActionOne != null;
    }

    public boolean isActionTwoRunning() {
        return currentActionTwo != null;
    }

    public void update() {
        TelemetryPacket packet = new TelemetryPacket();
        boolean sentPacket = false;

        if (currentActionOne != null) {
            boolean stillRunning = currentActionOne.run(packet);
            //sentPacket = true;
            if (!stillRunning) {
                currentActionOne = null;
            }
        }

        if (currentActionTwo != null) {
            boolean actionTwoStillRunning = currentActionTwo.run(packet);
            //sentPacket = true;
            if (!actionTwoStillRunning) {
                currentActionTwo = null;
            }
        }

        /* // For dashboard
        if (sentPacket) {
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
        */
    }
}
