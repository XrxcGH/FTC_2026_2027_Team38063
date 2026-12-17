package org.firstinspires.ftc.teamcode.dashboard;

import android.content.Context;

import com.kinetic.Kinetic;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Connects the robot code to the Kinetic dashboard (laptop app). The SDK calls {@link #register} once at startup.
 * Registers the config/ classes for live tuning: every non-final value can be changed from the laptop, saved on the robot,
 * or written back into its .java file (values read at INIT apply at the next INIT). Telemetry, OpModes, devices and the
 * Limelight stream need no code here.
 */
public final class DashboardSetup {
    /**
     * The Kinetic library version this code was last checked against. KineticVersionTest fails when the library copy
     * changes: work through docs/KINETIC.md "After a Kinetic update", then change this.
     */
    public static final String CHECKED_KINETIC_VERSION = "1.9.0";

    private static boolean registered;

    private DashboardSetup() {
    }

    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        if (registered) {
            return;
        }
        registered = true;
        // Poses use Pedro's field frame (inches from the RED audience corner).
        Kinetic.setFieldFrame("pedro");
        Kinetic.tunables(BioBuzzConstants.class, Controls.class, AutoAimSettings.class, AutoPlanning.class, DiagnosticsSettings.class,
                GameRules.class, FieldGeometry.class, HardwareNames.class);
        try {
            // Robot box on the Field widget: distances (in) from the center of rotation (the pose) to the front, rear, left and
            // right edges. That point is not the middle of the robot, so the box is drawn where the robot really is.
            Kinetic.setRobotExtents(BioBuzzConstants.Robot.FRONT_EXTENT_IN, BioBuzzConstants.Robot.REAR_EXTENT_IN,
                    BioBuzzConstants.Robot.LEFT_EXTENT_IN, BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
        try {
            // Gamepad labels for the app's Controllers page (after tunables, so saved button changes show).
            ControlLabels.publishAll();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }
}
