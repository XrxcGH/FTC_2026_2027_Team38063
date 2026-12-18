package org.firstinspires.ftc.teamcode.hardware;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * The action log: one line in the match log (tag "Act") for every action of the robot, AUTO and TELEOP. A line is written only when
 * something CHANGES (a motor or servo command, a button, a state), never every loop, so the log stays short. Each line has the
 * time since PLAY (s; since INIT in an OpMode that does not call {@link #start} at PLAY) and the robot's last known pose
 * (in, in, deg). Pull it from the hub: /sdcard/FIRST/matchlogs/.
 * Every OpMode starts a clean log at its INIT on its own ({@link #register}), so a diagnostic OpMode never shows the last OpMode's
 * pose or clock. Never throws: logging must not stop the robot.
 */
public final class ActionLog {
    /** Nanoseconds in one second (System.nanoTime() to s). */
    private static final double NANOS_PER_SEC = 1e9;

    private static final String TAG = "Act";
    private static final String POSE_TAG = "PoseCmp";
    /** A stick counts as moved past this (0-1). */
    private static final double STICK_MOVED = 0.1;

    private static long startNanos = System.nanoTime();
    private static Pose2 pose;            // formatted only when a line is written (not every loop)
    private static boolean poseKnown;
    private static final Map<String, String> LAST = new HashMap<String, String>();
    /** Numbers in a text (compiled once: changeWords runs every loop). */
    private static final java.util.regex.Pattern NUMBER = java.util.regex.Pattern.compile("[0-9]+(\\.[0-9]+)?");
    /** The OpMode manager {@link #register} listens to (a robot restart makes a new one). */
    private static OpModeManagerImpl hooked;

    private ActionLog() {
    }

    /** The SDK calls this once at startup: every OpMode's INIT then starts a new log (name of the OpMode, clock 0, no pose). */
    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        try {
            final OpModeManagerImpl manager = eventLoop.getOpModeManager();
            if (manager == null || manager == hooked) {
                return;           // already listening: one "----" line per INIT
            }
            hooked = manager;
            manager.registerListener(new OpModeManagerNotifier.Notifications() {
                @Override
                public void onOpModePreInit(OpMode opMode) {
                    try {
                        String name = manager.getActiveOpModeName();
                        if (!OpModeManagerImpl.DEFAULT_OP_MODE_NAME.equals(name)) {   // not the idle "stop" OpMode
                            start(name + ": INIT");
                        }
                    } catch (Throwable ignored) {
                        // never stop an OpMode for a log line
                    }
                }

                @Override
                public void onOpModePreStart(OpMode opMode) {
                }

                @Override
                public void onOpModePostStop(OpMode opMode) {
                }
            });
        } catch (Throwable ignored) {
            // no event loop: the OpModes' own start() calls still work
        }
    }

    /** Starts a new log (INIT or PLAY of an OpMode): the clock restarts at 0 and every value counts as new. */
    public static void start(String what) {
        startNanos = System.nanoTime();
        LAST.clear();
        pose = null;
        poseKnown = false;
        log("---- " + what);
    }

    /** The robot's pose for the next lines (in, in, rad heading); null = unknown. */
    public static void pose(Pose2 p) {
        pose = p;
        poseKnown = true;
    }

    private static String poseText() {
        if (!poseKnown) {
            return "";
        }
        return pose == null ? " @?" : String.format(Locale.ROOT, " @(%.1f, %.1f, %.0f deg)", pose.x, pose.y, Math.toDegrees(pose.heading));
    }

    /** Writes one line now. */
    public static void log(String what) {
        try {
            RobotLog.ii(TAG, String.format(Locale.ROOT, "%7.2f s %s%s", (System.nanoTime() - startNanos) / NANOS_PER_SEC, what, poseText()));
        } catch (Throwable ignored) {
            // no Android log (unit tests) or a format problem: never stop the robot for a log line
        }
    }

    /** Writes one pose-filter comparison line (tag "PoseCmp", same clock; tools/compare-pose-logs.py reads them). */
    public static void poseCompare(String what) {
        try {
            RobotLog.ii(POSE_TAG, String.format(Locale.ROOT, "%7.2f s %s", (System.nanoTime() - startNanos) / NANOS_PER_SEC, what));
        } catch (Throwable ignored) {
            // never stop the robot for a log line
        }
    }

    /** Writes "{@code key}: {@code value}" only if the value changed since the last call with this key. */
    public static void change(String key, String value) {
        if (!value.equals(LAST.put(key, value))) {
            log(key + ": " + value);
        }
    }

    /** As {@link #change(String, String)}, with {@code detail} added to the line but not compared (a number at the moment of the change). */
    public static void change(String key, String value, String detail) {
        if (!value.equals(LAST.put(key, value))) {
            log(key + ": " + value + detail);
        }
    }

    /**
     * As {@link #change(String, String)} for a text with live numbers in it (a range, a time left): written only when the words change,
     * not every time a number moves.
     */
    public static void changeWords(String key, String value) {
        String words = NUMBER.matcher(value).replaceAll("#");
        if (!words.equals(LAST.put(key + " (words)", words))) {
            log(key + ": " + value);
        }
    }

    /** As {@link #change(String, String)} for a number, rounded to {@code decimals}. */
    public static void change(String key, double value, int decimals) {
        change(key, String.format(Locale.ROOT, "%." + decimals + "f", value));
    }

    /** Logs every button press and release of a gamepad ("gamepad1 buttons: A, left bumper"), and when a stick starts or stops moving. */
    public static void gamepad(String name, Gamepad g) {
        if (g == null) {
            return;
        }
        StringBuilder held = new StringBuilder();
        for (Button b : Button.values()) {
            boolean down;
            try {
                down = GamepadButtons.pressed(g, b);
            } catch (RuntimeException e) {
                continue;
            }
            if (down) {
                held.append(held.length() == 0 ? "" : ", ").append(b.name());
            }
        }
        change(name + " buttons", held.length() == 0 ? "none" : held.toString());
        boolean left = Math.abs(g.left_stick_x) > STICK_MOVED || Math.abs(g.left_stick_y) > STICK_MOVED;
        boolean right = Math.abs(g.right_stick_x) > STICK_MOVED || Math.abs(g.right_stick_y) > STICK_MOVED;
        change(name + " sticks", (left ? "left moving" : "left still") + ", " + (right ? "right moving" : "right still"));
    }
}
