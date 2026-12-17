package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * TeleOp end game: when to leave for PARK. From {@code fromSec} on it times {@link ParkAssist}'s real road (its waypoints) with the
 * AUTO timing model plus a settle, and shows "PARK: leave in X s" (X = time left - drive - lead). One rumble when X reaches 0.
 * It only informs: no takeover, the driver still parks (hold the park button for park assist). Time is passed in (no clock).
 */
public final class ParkCue {

    /** Every number the cue uses (defaults from the config/ files). Units: s, in. */
    public static final class Config {
        /** TeleOp time (s after PLAY) the cue starts: the end game. */
        public double fromSec;
        /** TeleOp time (s after PLAY) the match ends. */
        public double matchEndSec;
        /** Extra time for the driver to react (s). */
        public double leadSec;
        /** Time to settle in the zone after the drive (s). */
        public double settleSec;
        /** The road is searched again at most this often (s), and only after the robot moved more than replanIn (in) from the last search. */
        public double replanSec;
        public double replanIn;
        /** At least this much of the robot (in) inside the LOADING ZONE = already parked: "stay", no rumble. */
        public double minOverlapIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.fromSec = BioBuzzConstants.Light.END_GAME_FROM_SEC;
            c.matchEndSec = GameRules.TELEOP_DURATION_SEC;
            c.leadSec = AutoAimSettings.Park.PARK_CUE_LEAD_SEC;
            c.settleSec = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
            c.replanSec = AutoAimSettings.Park.PARK_CUE_REPLAN_SEC;
            c.replanIn = AutoAimSettings.Park.PARK_CUE_REPLAN_IN;
            c.minOverlapIn = AutoAimSettings.Park.MIN_OVERLAP_IN;
            return c;
        }
    }

    /**
     * Most park spots the cue's road search wall-checks (park assist itself checks up to Park.MAX_ROUTE_CHECKS = 150). 20 gave the same
     * drive time (within 0.01 s) at 20 test poses and cuts the slowest searches 3-4 times (desktop probe, 2026-12-17).
     */
    public static final int ROUTE_CHECKS = 20;

    /** Park assist's settings with the cue's smaller road search: build the ParkAssist given to {@link #update} with these. */
    public static ParkAssist.Config assistConfig() {
        ParkAssist.Config c = ParkAssist.Config.fromConstants();
        c.maxRouteChecks = Math.min(c.maxRouteChecks, ROUTE_CHECKS);
        return c;
    }

    private final Config cfg;
    private final TimingModel timing;
    /** Seconds (s) of the last road found; NaN before the first one. */
    private double driveSec = Double.NaN;
    /** TeleOp time (s) the road was last searched, the last road found (null = none yet) and where the robot was then. */
    private double plannedAtSec = Double.NEGATIVE_INFINITY;
    private ParkAssist.Plan lastPlan;
    private Pose2 plannedFrom;
    /** True once the rumble was given (only one per match). */
    private boolean cued;
    /** True on the one loop the driver should feel the rumble. */
    private boolean rumbleNow;

    public ParkCue(Config cfg, TimingModel timing) {
        this.cfg = cfg;
        this.timing = timing;
    }

    /**
     * Seconds (s) to drive the {@code plan}'s road from {@code robot}: a straight move ({@link TimingModel#moveSeconds}) for each leg
     * through the waypoints (the last one also turns to the park heading), plus {@code settleSec} (s).
     */
    public static double driveSeconds(Pose2 robot, ParkAssist.Plan plan, TimingModel timing, double settleSec) {
        List<Pose2> stops = new ArrayList<Pose2>();
        for (double[] w : plan.waypoints) {
            stops.add(new Pose2(w[0], w[1], robot.heading));        // keeps its heading on the way
        }
        if (!stops.isEmpty()) {
            Pose2 last = stops.remove(stops.size() - 1);
            stops.add(new Pose2(last.x, last.y, plan.pose.heading));   // turns to the park heading on the last leg
        }
        stops.add(plan.pose);                                         // 0 s if the road already ends there
        double sec = 0.0;
        Pose2 at = robot;
        for (Pose2 p : stops) {
            sec += timing.moveSeconds(at, p);
            at = p;
        }
        return sec + settleSec;
    }

    /**
     * Call every loop. {@code nowSec} = s since TeleOp PLAY; {@code pose} = field pose (null = unknown); {@code assist} gives the road.
     * Returns the Driver Hub line ("PARK: leave in 3.4 s (drive 2.3 s)"), or "" before the end game.
     */
    public String update(double nowSec, Pose2 pose, ParkAssist assist) {
        return update(nowSec, pose, assist, false);
    }

    /**
     * As above; {@code busy} = an assist drives the robot (auto-score, park or FLOWER): no new road search then (it is slow), but the
     * last road is still timed from {@code pose}.
     */
    public String update(double nowSec, Pose2 pose, ParkAssist assist, boolean busy) {
        rumbleNow = false;
        if (nowSec < cfg.fromSec) {
            return "";
        }
        if (pose != null) {
            if (assist.overlapIn(pose) >= cfg.minOverlapIn) {
                return "PARK: in the LOADING ZONE, stay";        // already parked: no "leave NOW", no rumble
            }
            boolean moved = plannedFrom == null || pose.distanceTo(plannedFrom) > cfg.replanIn;
            if (!busy && moved && nowSec - plannedAtSec >= cfg.replanSec) {
                plannedAtSec = nowSec;
                plannedFrom = pose;             // also after no road: the same place gives the same answer
                ParkAssist.Plan plan = assist.choose(pose);       // a road search is slow (tens of ms): only now and then
                if (plan != null) {
                    lastPlan = plan;
                }   // no road now: keep the last one (leaving late is worse than a slightly old road)
            }
            if (lastPlan != null) {
                driveSec = driveSeconds(pose, lastPlan, timing, cfg.settleSec);     // the last road, timed from here (fast)
            }
        }
        if (Double.isNaN(driveSec)) {
            return pose == null ? "PARK: no time yet (needs the field position)"
                    : busy ? "PARK: no time yet (an assist is driving)" : "PARK: no safe road from here yet";
        }
        double leaveIn = leaveInSec(nowSec);
        if (leaveIn <= 0.0 && !cued) {
            cued = true;
            rumbleNow = true;
        }
        return leaveIn > 0.0 ? String.format(Locale.ROOT, "PARK: leave in %.1f s (drive %.1f s)", leaveIn, driveSec)
                : String.format(Locale.ROOT, "PARK: leave NOW (drive %.1f s)", driveSec);
    }

    /** Seconds (s) until the robot must leave: time left minus the drive and the lead; NaN before a road was found. */
    public double leaveInSec(double nowSec) {
        return cfg.matchEndSec - nowSec - driveSec - cfg.leadSec;
    }

    /** Seconds (s) of the last road found; NaN before the first. */
    public double driveSec() {
        return driveSec;
    }

    /** True on the one loop the cue reached 0 (rumble once per match). */
    public boolean rumbleNow() {
        return rumbleNow;
    }
}
