package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * The gate arm between the feeder and the flywheel (no FTC SDK, so it is unit-tested).
 * With a speed reading: it may open EARLY, while the robot aims and spins up, but only once the robot has stood still for
 * {@code stillSec} (s). If the robot moves before the first POLLEN is fed, it closes again (the opening time starts over).
 * With no speed reading (no odometry): the old rule, it opens once the flywheel is at speed.
 * The feeder may run only once the arm has had {@code openSec} (s) to swing fully open. Once a POLLEN was fed it stays open for the
 * rest of that shooting (the speed dips after each ball must not close it) and closes when shooting ends.
 */
public final class BallGate {
    // A gap between two updates longer than this (s) restarts the still clock: nobody watched the robot in between.
    static final double MAX_GAP_SEC = 0.25;     // above the slow-loop limit (0.2 s), so slow loops still let the gate open
    // Time (s) the arm needs to swing fully open; NaN = Gate.OPEN_SEC, read live.
    private final double openSec;
    // Still limits: speed (in/s), turn rate (deg/s), time still before opening (s); NaN = the Gate.STILL_* setting, read live.
    private final double stillSpeedInPerSec;
    private final double stillTurnDegPerSec;
    private final double stillSec;
    // True while the arm is told to be open.
    private boolean open;
    // When the open command was sent (s).
    private double openedAt = Double.NaN;
    // The time of the last update (s), for fullyOpen().
    private double lastNow = Double.NaN;
    // True once the feeder ran in this shooting: the gate then stays open until shooting ends.
    private boolean fed;
    // Since when the robot is still (s); NaN = moving or no speed reading.
    private double stillSince = Double.NaN;

    /** A gate with the robot's settings ({@code BioBuzzConstants.Gate}), read again each loop so Kinetic can change them. */
    public BallGate() {
        this(Double.NaN);
    }

    /** A gate that needs {@code openSec} (s) to open (NaN = use {@code Gate.OPEN_SEC} live); still limits from {@code Gate}. */
    public BallGate(double openSec) {
        this(openSec, Double.NaN, Double.NaN, Double.NaN);
    }

    /** For tests: opening time (s), still limits (in/s, deg/s) and still time (s). NaN = the {@code Gate} setting, read live. */
    public BallGate(double openSec, double stillSpeedInPerSec, double stillTurnDegPerSec, double stillSec) {
        this.openSec = openSec;
        this.stillSpeedInPerSec = stillSpeedInPerSec;
        this.stillTurnDegPerSec = stillTurnDegPerSec;
        this.stillSec = stillSec;
    }

    /**
     * Call once per loop when the robot's speed is NOT known (old rule). {@code shooting} = a shot is wanted now; false closes the
     * gate. {@code ready} = the flywheel is up to speed: the closed gate opens on the first ready loop. Time {@code nowSec} in s.
     */
    public void update(double nowSec, boolean shooting, boolean ready) {
        update(nowSec, shooting, ready, Double.NaN, Double.NaN, false);
    }

    /**
     * Call once per loop. {@code shooting} = aiming, spinning up or feeding for a shot now; false closes the gate.
     * {@code ready} = the flywheel is up to speed (used only with no speed reading).
     * {@code speedInPerSec} (in/s) and {@code turnDegPerSec} (deg/s): measured now; NaN = unknown, then the old rule.
     * {@code driveCommanded} = the drive is told to move this loop: counts as moving.
     */
    public void update(double nowSec, boolean shooting, boolean ready, double speedInPerSec, double turnDegPerSec,
                       boolean driveCommanded) {
        if (!Double.isNaN(lastNow) && nowSec - lastNow > MAX_GAP_SEC) {
            stillSince = Double.NaN;        // no updates for a while: the robot may have moved, start the still clock over
        }
        lastNow = nowSec;
        boolean known = !Double.isNaN(speedInPerSec) && !Double.isNaN(turnDegPerSec);
        boolean stillNow = known && !driveCommanded && Math.abs(speedInPerSec) <= stillSpeedLimit()
                && Math.abs(turnDegPerSec) <= stillTurnLimit();
        if (!stillNow) {
            stillSince = Double.NaN;
        } else if (Double.isNaN(stillSince)) {
            stillSince = nowSec;
        }
        if (!shooting) {
            close();
            return;
        }
        if (fed) {
            return;                         // a POLLEN went through: stay open for this shooting
        }
        if (!known) {
            if (!open && ready) {
                openNow(nowSec);            // old rule: open once at speed
            }
            return;
        }
        if (open && !stillNow) {
            open = false;                   // moved before the first POLLEN: close, the opening starts over
            openedAt = Double.NaN;
        } else if (!open && stillNow && nowSec - stillSince >= stillSeconds()) {
            openNow(nowSec);                // still long enough: open early
        }
    }

    /** Tell the gate the feeder ran this loop: from now on it stays open until shooting ends. */
    public void feederRan() {
        if (open) {
            fed = true;
        }
    }

    /** Closes the gate now (shooting is over). The still clock starts over too, so the next shot waits the full still time. */
    public void close() {
        open = false;
        openedAt = Double.NaN;
        fed = false;
        stillSince = Double.NaN;
    }

    /** True while the arm is told to be open (the servo goes to the open position). */
    public boolean commandedOpen() {
        return open;
    }

    /** True once the arm has had its opening time: only then may the feeder push a POLLEN. */
    public boolean fullyOpen() {
        return open && lastNow - openedAt >= openSeconds();
    }

    /** The opening time used now (s). */
    public double openSeconds() {
        return Double.isNaN(openSec) ? Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC) : openSec;
    }

    /** The time (s) the robot must be still before the gate opens early. */
    public double stillSeconds() {
        return Double.isNaN(stillSec) ? Math.max(0.0, BioBuzzConstants.Gate.STILL_SEC) : stillSec;
    }

    // The live settings are never looser than the feeder's own limits (AutoShoot.SHOT_MAX_*), even after a Kinetic change.
    private double stillSpeedLimit() {
        return Double.isNaN(stillSpeedInPerSec)
                ? Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S)
                : stillSpeedInPerSec;
    }

    private double stillTurnLimit() {
        return Double.isNaN(stillTurnDegPerSec)
                ? Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S)
                : stillTurnDegPerSec;
    }

    private void openNow(double nowSec) {
        open = true;
        openedAt = nowSec;
    }
}
