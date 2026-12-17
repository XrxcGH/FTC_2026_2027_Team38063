package org.firstinspires.ftc.teamcode.logic.shooting;

/**
 * Counts POLLEN launched by watching the flywheel speed dip each time a ball is pulled through it (no ball sensor).
 * A dip counts only if the shooter was at speed and the feeder runs. Then it waits for ready speed, for the speed to climb back
 * above the arm line, and for a quiet time: one ball counts once.
 * A flywheel that is at speed but sits under the dip line (inside the at-speed window) still arms: its dip is then measured from
 * the top speed since arming, one full dip deep, so every ball it fires can be counted.
 */
public final class ShotCounter {
    private final double dipFrac;
    private final double floorTps;
    private final double refractorySec;
    // Lowest speed below the target that may arm, as a fraction of the target (the at-speed window; never above the dip line).
    private final double armBelowFrac;

    // Shots counted since start().
    private int count;
    // True when the next dip will be counted as a shot.
    private boolean armed;
    // Top measured speed (ticks/s) since the counter armed.
    private double armedTopTps;
    // True once the feeder ran since the counter armed.
    private boolean fedSinceArmed;
    // Time (seconds) of the last counted shot; NaN until there is one.
    private double lastShotSec = Double.NaN;
    /** Last time (s) the feeder ran: a dip just after a short feeder pause still counts. */
    private double lastFeedSec = Double.NaN;
    /** A dip counts if the feeder ran within this (s): a one-loop feeder pause (a refusal flicker) must not lose a ball. */
    private static final double FEED_GRACE_SEC = 0.3;
    // Time (seconds) when start() was called; NaN before the first start().
    private double startSec = Double.NaN;

    /**
     * @param dipFrac       dip size below the target speed, as a fraction of the target (must be smaller than the
     *                      at-speed window of {@link FlywheelReady})
     * @param floorTps      extra slack, ticks/s (covers encoder noise)
     * @param refractorySec seconds after a counted shot during which the counter stays disarmed
     */
    public ShotCounter(double dipFrac, double floorTps, double refractorySec) {
        this(dipFrac, floorTps, refractorySec, dipFrac);
    }

    /**
     * Same, but the counter may also arm down to the bottom of the at-speed window.
     *
     * @param armBelowFrac how far below the target the flywheel still counts as at speed, as a fraction of the target
     *                     ({@link FlywheelReady}'s below fraction)
     */
    public ShotCounter(double dipFrac, double floorTps, double refractorySec, double armBelowFrac) {
        this.dipFrac = dipFrac;
        this.floorTps = floorTps;
        this.refractorySec = refractorySec;
        this.armBelowFrac = armBelowFrac;
    }

    /** Starts a new volley: zero shots, disarmed until the shooter reports ready. */
    public void start(double nowSec) {
        count = 0;
        armed = false;
        lastShotSec = Double.NaN;
        lastFeedSec = Double.NaN;
        startSec = nowSec;
    }

    /** Speed (ticks/s) below which a feeding flywheel has just launched a ball. */
    public double dipThreshold(double targetTps) {
        return targetTps * (1.0 - dipFrac) - floorTps;
    }

    /** Lowest speed (ticks/s) at which the counter may arm: the dip line, or the bottom of the at-speed window if that is lower. */
    public double armThreshold(double targetTps) {
        return Math.min(dipThreshold(targetTps), targetTps * (1.0 - armBelowFrac) - floorTps);
    }

    /**
     * Dip line (ticks/s) for the armed counter. Armed at or above the dip line: the dip line. Armed under it (a flywheel that settles
     * low): one full dip (target minus dip line) below the top speed since arming, so a steady low speed is not a ball.
     */
    private double armedDipLine(double targetTps) {
        double line = dipThreshold(targetTps);
        return armedTopTps >= line ? line : armedTopTps - (targetTps - line);
    }

    /**
     * Call once per loop. Returns true on the loop in which a new shot was counted.
     *
     * @param nowSec      logic clock, s
     * @param feeding     true while the feeder pushes a ball
     * @param atSpeed     debounced ready flag from {@link FlywheelReady}
     * @param targetTps   commanded flywheel speed, ticks/s
     * @param measuredTps measured flywheel speed, ticks/s
     */
    public boolean update(double nowSec, boolean feeding, boolean atSpeed, double targetTps, double measuredTps) {
        boolean refractoryOver = Double.isNaN(lastShotSec) || nowSec - lastShotSec >= refractorySec;
        // Disarmed: wait for ready speed, speed back above the arm line, and the quiet time.
        if (!armed) {
            if (atSpeed && refractoryOver && measuredTps >= armThreshold(targetTps)) {
                armed = true;
                armedTopTps = measuredTps;
                fedSinceArmed = false;
            }
            return false;
        }
        armedTopTps = Math.max(armedTopTps, measuredTps);
        fedSinceArmed |= feeding;
        if (feeding) {
            lastFeedSec = nowSec;
        }
        boolean fedJustNow = !Double.isNaN(lastFeedSec) && nowSec - lastFeedSec <= FEED_GRACE_SEC;
        // Armed under the dip line: the dip leaves the at-speed window (the feeder pauses) before it is deep enough, so a feed
        // since arming is enough. Otherwise the feeder must have run in the last FEED_GRACE_SEC.
        boolean fed = armedTopTps < dipThreshold(targetTps) ? fedSinceArmed : fedJustNow;
        // Armed: a dip after a feed means a ball just left.
        if (fed && targetTps > 0.0 && measuredTps < armedDipLine(targetTps)) {
            count++;
            lastShotSec = nowSec;
            armed = false;
            return true;
        }
        return false;
    }

    /** Shots counted since {@link #start}. */
    public int count() {
        return count;
    }

    /** Seconds since the last counted shot (or since the volley started). Used to detect an empty hopper. */
    public double secondsSinceLastShot(double nowSec) {
        double from = Double.isNaN(lastShotSec) ? startSec : lastShotSec;
        return Double.isNaN(from) ? 0.0 : nowSec - from;
    }

    /** True if the next dip would be counted. */
    public boolean armed() {
        return armed;
    }

    /**
     * True if a ball fed now would be counted: armed, or it would arm on this loop (same inputs as {@link #update}).
     * A flywheel under the arm line (or inside the quiet time) is not counted yet, so a ball fed then would leave uncounted.
     */
    public boolean canCount(double nowSec, boolean atSpeed, double targetTps, double measuredTps) {
        boolean refractoryOver = Double.isNaN(lastShotSec) || nowSec - lastShotSec >= refractorySec;
        return armed || (atSpeed && refractoryOver && measuredTps >= armThreshold(targetTps));
    }
}
