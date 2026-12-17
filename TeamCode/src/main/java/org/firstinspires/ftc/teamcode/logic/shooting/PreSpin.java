package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * TeleOp pre-spin (BioBuzzRobot only, pure Java): while RT is NOT held and nothing else uses the flywheel, spin it to the shot-table
 * speed for the camera's range whenever the camera saw our UP cell lately and close enough. Then a press of RT starts the auto-score
 * with a fast wheel. The gate stays closed and the feeder off (the hand controls keep them so). No pause for intake or driving.
 * When the camera has not seen the cell in range for {@code holdSec}, the speed goes back to 0 (the flywheel brakes, as before).
 * Units: s, in, ticks/s. AUTO's pre-spin is the route runner's own.
 */
public final class PreSpin {

    /** The settings (defaults from {@link AutoAimSettings.AutoShoot}). */
    public static final class Config {
        /** False = never pre-spin (the flywheel brakes whenever nothing shoots, as before). */
        public boolean enabled;
        /** Pre-spin only when the camera's range from the ball exit to the UP cell's aim point is at most this (in). */
        public double maxRangeIn;
        /** Keep the last pre-spin speed this long after the last good sighting (s), so a one-frame tag gap does not brake the wheel. */
        public double holdSec;

        /** The robot's real values. */
        public static Config fromConstants() {
            Config c = new Config();
            c.enabled = AutoAimSettings.AutoShoot.PRESPIN_ENABLED;
            c.maxRangeIn = AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN;
            c.holdSec = AutoAimSettings.AutoShoot.PRESPIN_HOLD_SEC;
            return c;
        }
    }

    private final Config cfg;
    private final ShotTable table;
    // Time (s) of the last loop with a good sighting; the speed (ticks/s, 0 = no pre-spin) and the range (in, NaN = none) it gave.
    private double lastGoodSec = Double.NEGATIVE_INFINITY;
    private double tps;
    private double rangeIn = Double.NaN;

    public PreSpin(Config cfg, ShotTable table) {
        this.cfg = cfg;
        this.table = table;
    }

    /**
     * True if something else uses the flywheel (or may in a moment), so there is no pre-spin: RT is held, the hand shoot button is
     * held, a jam is being cleared, or the park assist, the FLOWER assist or the auto-score is active.
     */
    public static boolean flywheelInUse(boolean shootButtonHeld, boolean handShootHeld, boolean unjamHeld, boolean parkActive,
                                        boolean flowerActive, boolean autoShootActive) {
        return shootButtonHeld || handShootHeld || unjamHeld || parkActive || flowerActive || autoShootActive;
    }

    /**
     * One loop. {@code inUse} = {@link #flywheelInUse}: then the pre-spin stops at once (no hold). {@code seenRangeIn} = the range
     * (in) of the camera's fresh view of our UP cell, NaN if the camera has not seen it lately.
     * Returns the flywheel speed to keep while nothing else uses it (ticks/s); 0 = no pre-spin (the flywheel brakes).
     */
    public double update(double nowSec, boolean inUse, double seenRangeIn) {
        if (!cfg.enabled || inUse) {
            reset();
            return 0.0;
        }
        if (!Double.isNaN(seenRangeIn) && seenRangeIn <= cfg.maxRangeIn) {
            lastGoodSec = nowSec;
            rangeIn = seenRangeIn;
            // the speed for the range the shot will use: inside the table, as the auto-score aims (RANGE_MARGIN_IN from each end)
            double m = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            tps = table.velocityAt(Math.max(table.minRange() + m, Math.min(table.maxRange() - m, seenRangeIn)));
        } else if (tps > 0.0 && nowSec - lastGoodSec > cfg.holdSec) {
            reset();
        }
        return tps;
    }

    /** Forgets the pre-spin (speed 0): the next update starts afresh. BioBuzzRobot calls it after a loop error. */
    public void reset() {
        lastGoodSec = Double.NEGATIVE_INFINITY;
        tps = 0.0;
        rangeIn = Double.NaN;
    }

    /** True while the last update asked for a pre-spin. */
    public boolean active() {
        return tps > 0.0;
    }

    /** The pre-spin speed of the last update (ticks/s; 0 = none). */
    public double targetTps() {
        return tps;
    }

    /** The camera range (in) the pre-spin speed is for; NaN when there is no pre-spin. */
    public double rangeIn() {
        return rangeIn;
    }
}
