package org.firstinspires.ftc.teamcode.dashboard;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.KineticMechanism;
import com.kinetic.KineticOdometry;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTopic;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotCounter;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * The values robot code sends to the Kinetic dashboard by hand (telemetry is sent automatically).
 * Topics: Robot/Status, Robot/HeadingDeg, Robot/Velocity, Drive/*, Shooter/*, Limelight/*, Field/Robot,
 * Field/Target (role targetPose: a dashed outline), Field/Start, Field/Path, Field/Auto (route plan) and Field/AutoStep (plan step
 * now). Each has a Kinetic role so the app's cards find it. The app draws the field itself.
 * Every method is cheap, safe to call every loop, never throws into robot code, and does nothing in competition mode.
 */
public final class DashboardHooks {
    /** Limelight frame rate is averaged over this many seconds. */
    private static final double FPS_WINDOW_SEC = 1.0;
    /** Tags that corrected the pose at most this long ago (s) draw it as a tag fix on the dashboard. */
    public static final double TAG_FIX_MAX_AGE_SEC = 0.25;
    /** The route plan topic: "Field/Auto", with progress in "Field/AutoStep". */
    private static final String ROUTE_TOPIC = "Auto";
    private static final int[] NO_TAGS = new int[0];

    // Limelight frame rate: frame count and time at the start of the current window (-1 = not started).
    private static long fpsWindowStartNanos;
    private static int fpsWindowStartFrames = -1;
    // Tag IDs last sent (null = none yet); a new array is made only for a new frame.
    private static int[] lastTagIds;
    // The route plan last sent and the progress number last sent.
    private static volatile AutoPlan autoPlan;
    private static volatile int lastRouteStep = Integer.MIN_VALUE;
    // Route step last marked on the Kinetic graphs (MAX_VALUE = done or stopped, MIN_VALUE = none yet).
    private static volatile int lastMarkedStep = Integer.MIN_VALUE;
    // Last value sent per two-way topic (see syncNumber).
    private static final Map<String, Double> lastNumbers = new HashMap<String, Double>();
    private static final Map<String, Boolean> lastToggles = new HashMap<String, Boolean>();
    // Status last sent (null = none yet).
    private static String lastStatusLevel;
    private static String lastStatusText;
    // At-speed window, built from the constants at INIT (see resetAtSpeedWindow); null = not built yet.
    private static volatile FlywheelReady atSpeedWindow;
    // Counts POLLEN launched since the last INIT (speed dips while feeding), for Shooter/Shots; null = not built yet.
    private static volatile ShotCounter launchCounter;
    // Last Shooter/Shots value sent (-1 = none yet).
    private static int lastLaunchSent = -1;

    /**
     * Topic handles with their roles, made once on first use (inside a try block, so a Kinetic problem cannot stop the
     * robot code). Names are the same as before roles were added.
     */
    private static final class Topics {
        // Same handle and meta as the odometry heading, so the two never fight.
        static final KineticTopic HEADING = Kinetic.topic("Robot/HeadingDeg").role(KineticRoles.HEADING).group("Robot")
                .units("deg");
        static final KineticOdometry ODOMETRY = Kinetic.odometry("Robot");
        static final KineticDrive DRIVE = Kinetic.drive("Drive");
        static final KineticMechanism SHOOTER = Kinetic.mechanism("Shooter").names("TargetTps", "VelocityTps", "AtSpeed")
                .units("ticks/s");
        static final KineticTopic SHOOTER_RANGE = Kinetic.topic("Shooter/RangeIn").role(KineticRoles.TARGET_RANGE)
                .group("Shooter").units("in");
        // POLLEN launched in this OpMode (starts at 0, never goes down): Kinetic's Practice Match page and shot log follow it.
        static final KineticTopic SHOTS = Kinetic.topic("Shooter/Shots").role(KineticRoles.LAUNCH_COUNT)
                .meta(KineticRoles.META_ELEMENT, "pollen").group("Shooter");
    }

    /** Limelight topic handles. Group "Limelight" lets the Camera widget draw its marker on the Limelight stream. */
    private static final class Vision {
        static final KineticTopic STATUS = limelight("status", KineticRoles.VISION_STATUS, null);
        static final KineticTopic VALID = limelight("valid", KineticRoles.VISION_VALID, null);
        static final KineticTopic AGE_MS = limelight("ageMs", KineticRoles.LATENCY_MS, "ms");
        static final KineticTopic TAG_COUNT = limelight("tagCount", KineticRoles.TAG_COUNT, null);
        static final KineticTopic TAGS = limelight("tags", KineticRoles.TAG_IDS, null);
        static final KineticTopic TX = limelight("tx", KineticRoles.TX, "deg");
        static final KineticTopic TY = limelight("ty", KineticRoles.TY, "deg");
        static final KineticTopic TA = limelight("ta", KineticRoles.TA, "%");
        static final KineticTopic TAG_ID = limelight("tagId", KineticRoles.TAG_ID, null);
        // Floor (horizontal) range to the nearest tag, not the straight-line range.
        static final KineticTopic RANGE_IN = limelight("rangeIn", KineticRoles.TARGET_RANGE, "in");
        static final KineticTopic FPS = limelight("fps", KineticRoles.FPS, "Hz");
        // No role: plain readouts.
        static final KineticTopic NEW_FRAME = Kinetic.topic("Limelight/newFrame");
        static final KineticTopic FORWARD_IN = Kinetic.topic("Limelight/forwardIn").units("in");
        static final KineticTopic LEFT_IN = Kinetic.topic("Limelight/leftIn").units("in");
        static final KineticTopic HEIGHT_IN = Kinetic.topic("Limelight/heightIn").units("in");

        private static KineticTopic limelight(String leaf, String role, String units) {
            return Kinetic.topic("Limelight/" + leaf).role(role).group("Limelight").units(units);
        }
    }

    // Tabs of our Kinetic layout (TeamCode/src/main/assets/kinetic/layout.json). KineticLayoutTest checks the names.
    /** Tab for "Auto Route Picker" at INIT: route on the field, picker, where to place the robot. */
    public static final String TAB_ROUTE = "Route";
    /** Tab for "Auto Route Picker" after PLAY (Kinetic switches tabs only at INIT). */
    public static final String TAB_AUTO = "Auto";
    /** Tab for "Shooter Tuner": flywheel tuner. The "Shot table" tab is opened by hand. */
    public static final String TAB_FLYWHEEL = "Flywheel";
    /** Tab for "Limelight Diagnostic": camera stream and tag numbers. */
    public static final String TAB_VISION = "Vision";
    /** Tab for "Pedro Pose Live", "Pinpoint Live" and the 2 path tests: field and pose (not Pinpoint Live: raw pod ticks only). */
    public static final String TAB_DRIVE = "Drive";
    /** Tab for "00 Robot Check": hubs, power, loop time, devices. */
    public static final String TAB_HEALTH = "Health";
    /** Kinetic picks its own tab at INIT too, so the tab is sent again this long after INIT (ms). */
    private static final long TAB_RESEND_MS = 1000;
    /** A tab still waiting this long (ms) is dropped, not sent: its OpMode never called loopTick(). */
    private static final long TAB_FORGET_MS = 5000;

    private static String pendingTab;
    private static long tabSentMs;

    private DashboardHooks() {
    }

    /**
     * Opens one tab of our Kinetic layout. Call once in init(). It is sent again about 1 s later from loopTick(),
     * because Kinetic also switches tabs by itself when an OpMode starts INIT.
     */
    public static void tab(String name) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Kinetic.selectTab(name);
            pendingTab = name;
            tabSentMs = System.currentTimeMillis();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Sends the INIT tab once more, TAB_RESEND_MS after tab(). Older than TAB_FORGET_MS: dropped (it was another OpMode's tab). */
    private static void resendTab() {
        if (pendingTab == null) {
            return;
        }
        long age = System.currentTimeMillis() - tabSentMs;
        if (age >= TAB_RESEND_MS && age < TAB_FORGET_MS) {
            Kinetic.selectTab(pendingTab);
        }
        if (age >= TAB_RESEND_MS) {
            pendingTab = null;
        }
    }

    // ------------------------------------------------------------------------------------------------ robot

    /**
     * Loop time: call as the FIRST line of init_loop() and loop(). Kinetic.loop() times each loop; the library sends
     * "Robot/LoopMs" (mean), LoopMsP95, LoopMsMax and LoopHz once a second. Our code no longer puts Robot/LoopMs.
     */
    public static void loopTick() {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            ControlLabels.publishIfMissed(); // labels missed at boot (competition mode was on)
            resendTab();
            Kinetic.loop();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * The status line in the app ("ok", "info", "warn" or "error", plus a short text). Sends only when level or text
     * changed. Build the text only when something happens, not every loop.
     */
    public static void status(String level, String text) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (same(level, lastStatusLevel) && same(text, lastStatusText)) {
                return;
            }
            Kinetic.status(level, text);
            lastStatusLevel = level;
            lastStatusText = text;
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Same object, or equal text (null-safe). */
    private static boolean same(String a, String b) {
        return a == b || (a != null && a.equals(b));
    }

    /**
     * Robot heading from the IMU (rad, counter-clockwise): "Robot/HeadingDeg" in degrees. In Manual TeleOp this is the
     * IMU heading from the driver's zero. OpModes that send {@link #pose} get the heading from there.
     */
    public static void heading(double headingRad) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.HEADING.put(Math.toDegrees(headingRad));
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Mecanum wheel powers (-1 to 1) for the app's Drive card: "Drive/frontLeft/power" and the other 3. */
    public static void wheels(double fl, double fr, double bl, double br) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.DRIVE.wheels(fl, fr, bl, br).send();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ field

    /**
     * Robot pose (in, rad, field frame) and its speed (in/s, in/s, rad/s; field frame, NaN = unknown). Sends
     * "Field/Robot", "Robot/HeadingDeg" (deg) and "Robot/Velocity". {@code tagsUsed} = tags that really corrected this
     * pose just now (see {@link #tagsUsed}); 0 = odometry only. 1 or more draws a green "tag fix", so never pass raw tags in view.
     */
    public static void pose(Pose2 pose, double vxInS, double vyInS, double omegaRadS, int tagsUsed) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                // NaN speed is still sent, so an old speed never stays on the card
                Topics.ODOMETRY.pose(pose.x, pose.y, pose.heading).velocity(vxInS, vyInS, omegaRadS)
                        .tagsInView(Math.max(0, tagsUsed)).send();
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * Tags for {@link #pose}: {@code tagCount} if the camera corrected the pose at most {@link #TAG_FIX_MAX_AGE_SEC} ago,
     * else 0. {@code secondsSinceCamera} = seconds since a camera image last changed the pose (+infinity = never).
     */
    public static int tagsUsed(int tagCount, double secondsSinceCamera) {
        return secondsSinceCamera >= 0.0 && secondsSinceCamera <= TAG_FIX_MAX_AGE_SEC ? Math.max(0, tagCount) : 0;
    }

    /**
     * Where the robot drives to now (a hold pose, or the end of a path): "Field/Target" (field frame, inches, heading in radians),
     * drawn as a dashed outline.
     */
    public static void target(Pose2 pose) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                Kinetic.targetPose(pose.x, pose.y, pose.heading);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** The start pose of the chosen autonomous route. */
    public static void start(Pose2 pose) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                Kinetic.pose("Start", pose.x, pose.y, pose.heading);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** A waypoint route the robot starts following: the start pose, then each {x, y} (in). */
    public static void route(Pose2 start, List<double[]> waypoints) {
        try {
            double[] xy = new double[(waypoints.size() + 1) * 2];
            xy[0] = start.x;
            xy[1] = start.y;
            for (int i = 0; i < waypoints.size(); i++) {
                xy[2 * i + 2] = waypoints.get(i)[0];
                xy[2 * i + 3] = waypoints.get(i)[1];
            }
            Kinetic.path("Path", xy);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** One DRIVE leg (straight or curved), sampled every {@link AutoPlan#SAMPLE_IN} inches. */
    public static void leg(DrivePath leg) {
        try {
            Kinetic.path("Path", AutoPlan.sample(leg));
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ route plan

    /**
     * Sends the chosen route as the plan "Field/Auto" (see {@link AutoPlan}) and keeps it for {@link #routeProgress}.
     * Call when the route or alliance changes and once at PLAY, not every loop. {@code c} is already in that alliance's frame.
     */
    public static void plan(RoutePicker.Choice c, Alliance alliance) {
        try {
            AutoPlan p = AutoPlan.of(ROUTE_TOPIC, c.analysis, c.issues, alliance);
            p.plan.send();
            autoPlan = p;
            lastRouteStep = Integer.MIN_VALUE;   // next progress call always sends
            lastMarkedStep = Integer.MIN_VALUE;  // and marks the first step again
        } catch (Throwable t) {
            try {
                Kinetic.log("warn", "dashboard", "Route plan failed: " + t);
            } catch (Throwable ignored) {
                // the dashboard is optional
            }
        }
    }

    /**
     * Sends "Field/AutoStep", the plan step running now (a route stopped early stays on its step, not "done").
     * Sends only when the step changes; call every loop while the route runs.
     */
    public static void routeProgress(RouteExecutor executor) {
        try {
            AutoPlan p = autoPlan;
            if (executor == null || p == null) {
                routeStep(-1);
                return;
            }
            // FINISHED gives the end step, STOPPED the step it stopped in
            int index = p.planIndex(executor.stepIndex(), executor.phase());
            routeStep(index);
            markRouteStep(executor.stepIndex(), executor.phase());
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * A Kinetic mark (a labeled tick on the graphs and recordings) when the route starts a new step, finishes or stops.
     * "Auto step 3" = route step 3 (counted from 1). Nothing in competition mode.
     */
    static void markRouteStep(int stepIndex, RouteExecutor.Phase phase) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        boolean done = phase == RouteExecutor.Phase.FINISHED || phase == RouteExecutor.Phase.STOPPED;
        int key = done ? Integer.MAX_VALUE : stepIndex;
        if (stepIndex < 0 || key == lastMarkedStep) {
            return;
        }
        lastMarkedStep = key;
        Kinetic.mark(done ? (phase == RouteExecutor.Phase.FINISHED ? "Auto done" : "Auto stopped") : "Auto step " + (stepIndex + 1));
    }

    /** Sends "Field/AutoStep" = {@code planIndex} if it changed; -1 = the route is not running. */
    public static void routeStep(int planIndex) {
        try {
            if (planIndex != lastRouteStep) {
                Kinetic.routeStep(ROUTE_TOPIC, planIndex);
                lastRouteStep = planIndex;
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ shooter

    /**
     * Flywheel target and measured speed (ticks/s), sent as the Kinetic mechanism "Shooter": Shooter/TargetTps,
     * Shooter/VelocityTps and Shooter/AtSpeed (in the at-speed window right now, no debounce). Called by Launcher.velocity().
     */
    public static void shooter(double targetTps, double measuredTps) {
        shooter(targetTps, measuredTps, false);
    }

    /**
     * Same as {@link #shooter(double, double)}, and counts a launched POLLEN on each speed dip while {@code feeding}
     * (Shooter/Shots, role launchCount). An estimate: no ball sensor. Called by Launcher.velocity().
     */
    public static void shooter(double targetTps, double measuredTps, boolean feeding) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            boolean inWindow = atSpeedWindow().rawInWindow(targetTps, measuredTps);
            Topics.SHOOTER.setpoint(targetTps).measured(measuredTps).atTarget(inWindow).send();
            countLaunches(feeding, inWindow, targetTps, measuredTps);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // Feeds the launch counter and sends Shooter/Shots when the count changed (no send in other loops).
    private static void countLaunches(boolean feeding, boolean inWindow, double targetTps, double measuredTps) {
        ShotCounter c = launchCounter;
        if (c == null) {
            resetAtSpeedWindow();
            c = launchCounter;
        }
        if (Double.isNaN(measuredTps)) {
            return;
        }
        c.update(System.nanoTime() / 1e9, feeding, inWindow, targetTps, measuredTps);
        int total = c.count();
        if (total != lastLaunchSent) {
            Topics.SHOTS.put(total);
            if (total > 0 && total > lastLaunchSent) {
                Kinetic.mark("Shot " + total);   // a tick on the Kinetic graphs and recordings
            }
            lastLaunchSent = total;
        }
    }

    /**
     * Rebuilds the Shooter/AtSpeed window from the 3 AT_SPEED constants now. Called at INIT (Launcher setup), the same time
     * the robot's own at-speed logic copies them, so the dashboard flag matches what the robot uses.
     */
    public static void resetAtSpeedWindow() {
        try {
            atSpeedWindow = new FlywheelReady(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC,
                    BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS, 0.0, 0.0);
            // New OpMode: the launch count starts again at 0 (sent on the next shooter() call).
            // counts the same way auto-shoot does (arms anywhere in the at-speed window)
            ShotCounter c = new ShotCounter(BioBuzzConstants.Shooter.SHOT_DIP_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS,
                    BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC, BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC);
            c.start(System.nanoTime() / 1e9);
            lastLaunchSent = -1;
            launchCounter = c;
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** The at-speed window from the last INIT (built now if there was none). */
    private static FlywheelReady atSpeedWindow() {
        if (atSpeedWindow == null) {
            resetAtSpeedWindow();
        }
        return atSpeedWindow;
    }

    /** Range (in) the shot is labelled with: the Shooter Tuner's range, or the planner's. Used by the app's shot table. */
    public static void range(double rangeIn) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.SHOOTER_RANGE.put(rangeIn);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ vision

    /** One Limelight snapshot (called by LimelightVision.read). Tag IDs are re-sent only on a new frame. */
    public static void vision(VisionFrame frame, int framesSeen) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            int n = frame.tags.size();
            Vision.STATUS.put(frame.status.name());
            Vision.VALID.put(frame.usable() && n > 0);
            Vision.NEW_FRAME.put(frame.newFrame);
            Vision.AGE_MS.put(frame.ageSec * 1000.0);
            Vision.TAG_COUNT.put(n);
            TagObservation nearest = null;
            for (int i = 0; i < n; i++) {
                TagObservation t = frame.tags.get(i);
                // Nearest tag with a 3D position wins; else the first tag.
                if (nearest == null || (t.hasPosition && (!nearest.hasPosition || t.horizontalRangeIn() < nearest.horizontalRangeIn()))) {
                    nearest = t;
                }
            }
            int[] last = lastTagIds;
            if (last == null || frame.newFrame || last.length != n) {
                int[] ids = n == 0 ? NO_TAGS : new int[n];
                for (int i = 0; i < n; i++) {
                    ids[i] = frame.tags.get(i).id;
                }
                lastTagIds = ids;
                Vision.TAGS.put(ids);
            }
            if (nearest != null) {
                Vision.TX.put(nearest.txDeg);
                Vision.TY.put(nearest.tyDeg);
                Vision.TA.put(nearest.areaPct);
                Vision.TAG_ID.put(nearest.id);
                if (nearest.hasPosition) {
                    Vision.RANGE_IN.put(nearest.horizontalRangeIn());
                    Vision.FORWARD_IN.put(nearest.forwardIn);
                    Vision.LEFT_IN.put(nearest.leftIn);
                    Vision.HEIGHT_IN.put(nearest.heightIn);
                }
            }
            long now = System.nanoTime();
            double sec = (now - fpsWindowStartNanos) / 1.0e9;
            if (fpsWindowStartFrames < 0) {
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            } else if (sec >= FPS_WINDOW_SEC) {
                Vision.FPS.put((framesSeen - fpsWindowStartFrames) / sec);
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ two-way inputs

    /**
     * A number both the gamepad and the dashboard can change. Returns the dashboard's value if it changed since the last
     * call, else {@code robotValue}. Call once per loop.
     */
    public static double syncNumber(String name, double robotValue) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            return sync(name, robotValue, Kinetic.number(name, robotValue), Double.NaN, Double.NaN);
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /**
     * Same as {@link #syncNumber(String, double)}, shown as a slider from {@code min} to {@code max} moving by
     * {@code step} (same units as the value). The dashboard cannot set a value outside the range; the robot value is
     * passed through as it is.
     */
    public static double syncNumber(String name, double robotValue, double min, double max, double step) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            return sync(name, robotValue, Kinetic.number(name, robotValue, min, max, step), min, max);
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** Picks the dashboard value if it moved since the last call (compared inside [min, max]; NaN = open), then sends it. */
    private static double sync(String name, double robotValue, double dash, double min, double max) {
        Double last = lastNumbers.get(name);
        // the dashboard clamps what it returns, so compare with the clamped last value
        double result = (last != null && dash != clamp(last, min, max)) ? dash : robotValue;
        Kinetic.put(name, result);
        if (last == null || last != result) {
            lastNumbers.put(name, result);
        }
        return result;
    }

    private static double clamp(double v, double min, double max) {
        if (!Double.isNaN(min) && v < min) {
            return min;
        }
        if (!Double.isNaN(max) && v > max) {
            return max;
        }
        return v;
    }

    /** Same as {@link #syncNumber} for an on/off switch. */
    public static boolean syncToggle(String name, boolean robotValue) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            Boolean last = lastToggles.get(name);
            boolean dash = Kinetic.toggle(name, robotValue);
            boolean result = (last != null && dash != last) ? dash : robotValue;
            Kinetic.put(name, result);
            lastToggles.put(name, result);
            return result;
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** True once each time the dashboard button is pressed. */
    public static boolean button(String name) {
        if (Kinetic.isCompetitionMode()) {
            return false;
        }
        try {
            return Kinetic.button(name);
        } catch (Throwable ignored) {
            return false;
        }
    }
}
