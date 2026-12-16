package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * "Pinpoint Live": shows what the odometry pods measure, motors OFF. Push it straight forward, then left, {@code PUSH_DISTANCE_IN} (in).
 * Ticks stuck at 0 or FAULT_... = loose pod cable (X port = forward pod, Y = sideways). The pod kind that matches goes in {@code podType}.
 */
@TeleOp(name = "Pinpoint Live", group = "1 Start here")
public class PinpointLive extends OpMode {
    private GoBildaPinpointDriver pinpoint;
    // Pod counts at PLAY, so each push starts from zero.
    private int zeroX;
    private int zeroY;

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);   // Kinetic laptop: open our "Drive" tab
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
    }

    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        pinpoint.update();
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addLine("Wait for READY, then PLAY. Motors stay off.");
    }

    @Override
    public void start() {
        pinpoint.update();
        zeroX = pinpoint.getEncoderX();
        zeroY = pinpoint.getEncoderY();
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        pinpoint.update();
        int forwardTicks = pinpoint.getEncoderX() - zeroX;
        int sidewaysTicks = pinpoint.getEncoderY() - zeroY;
        telemetry.addData("Status", pinpoint.getDeviceStatus());
        // ticks, then inches for 4-bar pods | swingarm pods
        telemetry.addData("Fwd", forwardTicks + " ticks  " + inches(forwardTicks, DiagnosticsSettings.PinpointLive.FOUR_BAR_TICKS_PER_MM)
                + " | " + inches(forwardTicks, DiagnosticsSettings.PinpointLive.SWINGARM_TICKS_PER_MM) + " in");
        telemetry.addData("Side", sidewaysTicks + " ticks  " + inches(sidewaysTicks, DiagnosticsSettings.PinpointLive.FOUR_BAR_TICKS_PER_MM)
                + " | " + inches(sidewaysTicks, DiagnosticsSettings.PinpointLive.SWINGARM_TICKS_PER_MM) + " in");
        telemetry.addData("Heading", String.format("%.1f deg", pinpoint.getHeading(AngleUnit.DEGREES)));
        telemetry.addLine("Push " + DiagnosticsSettings.PinpointLive.PUSH_DISTANCE_IN + " in: 4-bar | swingarm");
    }

    // Ticks of one pod as inches, using the pod kind's ticks per mm.
    private static double inches(int ticks, double ticksPerMm) {
        return DistanceUnit.MM.toInches(ticks / ticksPerMm);
    }
}
