package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.List;
import java.util.Locale;

/**
 * How one AUTO move may speed up, cruise and stop. Loose POLLEN roll the opposite way to the robot's push, and the flywheel is at
 * the BACK, so a push toward the FRONT (speeding up front first, or stopping while backing) sends them into the flywheel.
 * While POLLEN are held that push is kept gentle ({@code Auto.GENTLE_START_IN_PER_SEC2}, {@code Auto.GENTLE_STOP_IN_PER_SEC2}); a push
 * toward the back stays normal. A GENTLE leg (M^2's creep to its hold) always stops gently; a leg that must clear a partner's way never does
 * ({@link LegStop}).
 * A gentle stop slows down to {@link #STOP_FLOOR_IN_S} at the end point, then Pedro's own end brake stops the robot.
 * A speed zone of the leg's {@link PathPlan} caps the speed between two places on the leg, and the robot slows down before it.
 * The plan ({@link TimingModel}), the runner, the robot's drive and the test robot all use these same numbers.
 */
public final class LegMotion {
    /** A front share (0-1) below this counts as sideways: no limit needed. */
    private static final double SOME_SHARE = 0.05;
    /** Speed (in/s) a gentle stop slows down to at the end point: Pedro's end brake stops the robot from there (a tiny push). */
    public static final double STOP_FLOOR_IN_S = 4.0;
    /** Points checked along the start and the end of a leg for its front share. */
    private static final int SHARE_SAMPLES = 10;
    /** Top speed on the move (in/s): the leg's share of the cruise speed, lower if the robot must turn a lot on the way. */
    public final double cruiseInS;
    /** Most speeding up at the start (in/s^2). */
    public final double startAccelInS2;
    /** Most slowing down at the end (in/s^2). */
    public final double endDecelInS2;
    /** True if the drive must keep to the start or the stop limit (POLLEN held and a push toward the front, or a GENTLE leg). */
    public final boolean gentleStart;
    public final boolean gentleStop;
    // speed zones: start and end along the leg (in) and top speed there (in/s)
    private final double[] zoneFromIn;
    private final double[] zoneToIn;
    private final double[] zoneCapInS;

    public LegMotion(double cruiseInS, double startAccelInS2, double endDecelInS2, boolean gentleStart, boolean gentleStop) {
        this(cruiseInS, startAccelInS2, endDecelInS2, gentleStart, gentleStop, new double[0], new double[0], new double[0]);
    }

    private LegMotion(double cruiseInS, double startAccelInS2, double endDecelInS2, boolean gentleStart, boolean gentleStop,
                      double[] zoneFromIn, double[] zoneToIn, double[] zoneCapInS) {
        this.zoneFromIn = zoneFromIn;
        this.zoneToIn = zoneToIn;
        this.zoneCapInS = zoneCapInS;
        this.cruiseInS = cruiseInS;
        this.startAccelInS2 = startAccelInS2;
        this.endDecelInS2 = endDecelInS2;
        this.gentleStart = gentleStart;
        this.gentleStop = gentleStop;
    }

    /**
     * The limits of one leg.
     * @param cruiseInS top speed on the path (in/s), already times the leg's speed share
     * @param accelInS2 normal speeding up and slowing down (in/s^2)
     * @param gentleStartInS2 most speeding up front first while POLLEN are held (in/s^2)
     * @param gentleStopInS2 most braking of a backing move while POLLEN are held, or of a gentle-stop leg (in/s^2)
     * @param turnRateDegS fastest turn while driving (deg/s): a leg that turns a lot drives slower so the heading keeps up
     * @param turnAlongRad turning done while driving (rad), not the turn on the spot before the leg
     */
    public static LegMotion of(DrivePath leg, boolean pollenHeld, double cruiseInS, double accelInS2, double gentleStartInS2,
                               double gentleStopInS2, double turnRateDegS, double turnAlongRad) {
        double soft = gentleStartInS2 > 0.0 ? Math.min(accelInS2, gentleStartInS2) : accelInS2;
        double brake = gentleStopInS2 > 0.0 ? Math.min(accelInS2, gentleStopInS2) : accelInS2;
        double cruise = cruiseInS;
        double turnDeg = Math.toDegrees(Math.abs(turnAlongRad));
        if (turnDeg > 1e-6 && leg.length() > 1e-6 && turnRateDegS > 0.0) {
            cruise = Math.min(cruise, leg.length() * turnRateDegS / turnDeg);
        }
        // the share toward the front over the inches where the robot speeds up, and where it stops
        double rampIn = Math.min(leg.length(), cruise * cruise / (2.0 * soft));
        double stopIn = Math.min(leg.length(), cruise * cruise / (2.0 * brake));
        double frontAtStart = mostFront(leg, 0.0, rampIn);
        double frontAtEnd = -mostFront(leg, leg.length() - stopIn, leg.length(), -1.0);
        double start = accelInS2;
        double end = accelInS2;
        // gentle = the drive is held to these limits (else it speeds up and brakes as hard as it can)
        boolean gentleStart = pollenHeld && frontAtStart > SOME_SHARE;
        boolean gentleStop = pollenHeld && frontAtEnd < -SOME_SHARE && leg.stop() != LegStop.QUICK;
        if (gentleStart) {
            start = Math.min(accelInS2, soft / frontAtStart);       // speeding up front first
        }
        if (gentleStop) {
            end = Math.min(accelInS2, brake / -frontAtEnd);         // stopping while backing
        }
        if (leg.stop() == LegStop.GENTLE) {
            end = Math.min(end, brake);                             // a GENTLE leg: stop on the spot
            gentleStop = true;
        }
        // speed zones of the plan, in inches along the leg and in/s
        List<PathPlan.SpeedZone> zones = leg.plan().speedZones();
        double[] from = new double[zones.size()];
        double[] to = new double[zones.size()];
        double[] cap = new double[zones.size()];
        for (int i = 0; i < zones.size(); i++) {
            from[i] = zones.get(i).from * leg.length();
            to[i] = zones.get(i).to * leg.length();
            cap[i] = Math.min(cruise, cruiseInS * zones.get(i).speedFraction);
        }
        return new LegMotion(cruise, start, end, gentleStart, gentleStop, from, to, cap);
    }

    /** True if the leg has speed zones. */
    public boolean hasZones() {
        return zoneCapInS.length > 0;
    }

    /**
     * Speed limit (in/s) of the speed zones {@code alongIn} inches into the leg: the zone's top speed inside it, and a slow-down at
     * the stop limit before it. Infinity if no zone limits it.
     */
    public double zoneCapInS(double alongIn) {
        double cap = Double.POSITIVE_INFINITY;
        for (int i = 0; i < zoneCapInS.length; i++) {
            if (alongIn >= zoneFromIn[i] && alongIn <= zoneToIn[i]) {
                cap = Math.min(cap, zoneCapInS[i]);
            } else if (alongIn < zoneFromIn[i]) {
                double v = zoneCapInS[i];
                cap = Math.min(cap, Math.sqrt(v * v + 2.0 * endDecelInS2 * (zoneFromIn[i] - alongIn)));
            }
        }
        return cap;
    }

    /** Extra time (s) the speed zones add to a move of {@code distanceIn} at top speed {@code peak} (in/s): slow inside, slow down and speed up. */
    private double zoneSeconds(double distanceIn, double peak) {
        double extra = 0.0;
        for (int i = 0; i < zoneCapInS.length; i++) {
            double v = zoneCapInS[i];
            double len = Math.max(0.0, Math.min(zoneToIn[i], distanceIn) - zoneFromIn[i]);
            if (v >= peak - 1e-9 || len <= 0.0) {
                continue;
            }
            // slow inside the zone, plus slowing down before it and speeding up after it
            extra += len * (1.0 / v - 1.0 / peak);
            extra += (peak - v) * (peak - v) / (2.0 * peak) * (1.0 / endDecelInS2 + 1.0 / startAccelInS2);
        }
        return extra;
    }

    /** The largest front share between arc lengths {@code fromIn} and {@code toIn} (in). */
    private static double mostFront(DrivePath leg, double fromIn, double toIn) {
        return mostFront(leg, fromIn, toIn, 1.0);
    }

    /** The largest of {@code sign} x front share between two arc lengths (in), checked at SHARE_SAMPLES + 1 points. */
    private static double mostFront(DrivePath leg, double fromIn, double toIn, double sign) {
        double best = Double.NEGATIVE_INFINITY;
        for (int i = 0; i <= SHARE_SAMPLES; i++) {
            best = Math.max(best, sign * frontShare(leg, fromIn + (toIn - fromIn) * i / (double) SHARE_SAMPLES));
        }
        return best;
    }

    /**
     * Share of the move that goes toward the robot's FRONT at arc length {@code s}: +1 front first, -1 backing, 0 sideways.
     * A path with no length: 0.
     */
    public static double frontShare(DrivePath leg, double s) {
        if (leg.length() < 1e-6) {
            return 0.0;
        }
        return Math.cos(leg.directionAt(s) - leg.headingAt(s));
    }

    /** Speed limit (in/s) {@code elapsedSec} after the move started at {@code startSpeedInS}: a ramp up to the cruise speed. */
    public double rampCapInS(double elapsedSec, double startSpeedInS) {
        return Math.min(cruiseInS, Math.max(0.0, startSpeedInS) + startAccelInS2 * Math.max(0.0, elapsedSec));
    }

    /**
     * Speed limit (in/s) of a gentle stop with {@code remainingIn} inches to go: the speed from which the robot slows down at the
     * end limit and reaches the end point at {@link #STOP_FLOOR_IN_S}.
     */
    public double stopCapInS(double remainingIn) {
        double end = endSpeedInS();
        return Math.sqrt(end * end + 2.0 * endDecelInS2 * Math.max(0.0, remainingIn));
    }

    /** Speed (in/s) at the end point before Pedro's end brake: {@link #STOP_FLOOR_IN_S} after a gentle stop, else 0. */
    public double endSpeedInS() {
        return gentleStop ? Math.min(STOP_FLOOR_IN_S, cruiseInS) : 0.0;
    }

    /**
     * Time (s) to drive {@code distanceIn} from rest: speed up, cruise, slow down to the end speed, then the end brake (counted as
     * no time). A short move never reaches the cruise speed.
     */
    public double seconds(double distanceIn) {
        if (distanceIn <= 1e-9) {
            return 0.0;
        }
        return plainSeconds(distanceIn) + zoneSeconds(distanceIn, peakSpeed(distanceIn));
    }

    /** As {@link #seconds} without the speed zones. */
    private double plainSeconds(double distanceIn) {
        double peak = peakSpeed(distanceIn);
        double end = Math.min(endSpeedInS(), peak);
        double up = peak * peak / (2.0 * startAccelInS2);
        double down = (peak * peak - end * end) / (2.0 * endDecelInS2);
        return peak / startAccelInS2 + (peak - end) / endDecelInS2 + Math.max(0.0, distanceIn - up - down) / peak;
    }

    /** Distance covered (in) {@code sec} seconds after a move of {@code distanceIn} starts (the profile of {@link #seconds}). */
    public double distanceAfter(double distanceIn, double sec) {
        if (sec <= 0.0 || distanceIn <= 1e-9) {
            return 0.0;
        }
        double total = seconds(distanceIn);
        if (sec >= total) {
            return distanceIn;
        }
        // speed zones: the same profile, stretched over the longer time
        sec *= plainSeconds(distanceIn) / total;
        total = plainSeconds(distanceIn);
        double peak = peakSpeed(distanceIn);
        double end = Math.min(endSpeedInS(), peak);
        double upSec = peak / startAccelInS2;
        double downSec = (peak - end) / endDecelInS2;
        if (sec <= upSec) {
            return 0.5 * startAccelInS2 * sec * sec;                                   // speeding up
        }
        double left = total - sec;
        if (left <= downSec) {
            return distanceIn - (end * left + 0.5 * endDecelInS2 * left * left);       // slowing down
        }
        return 0.5 * startAccelInS2 * upSec * upSec + peak * (sec - upSec);           // cruising
    }

    /** Top speed (in/s) of a move of {@code distanceIn}: the cruise speed, or less if the move is too short to reach it. */
    private double peakSpeed(double distanceIn) {
        double a1 = startAccelInS2;
        double a2 = endDecelInS2;
        double end = endSpeedInS();
        double v = cruiseInS;
        if (distanceIn >= v * v / (2.0 * a1) + (v * v - end * end) / (2.0 * a2)) {
            return v;
        }
        double peak = Math.sqrt((distanceIn + end * end / (2.0 * a2)) * 2.0 * a1 * a2 / (a1 + a2));
        // shorter still: it never gets faster than the end speed, so it speeds up all the way and the end brake stops it
        return peak >= end ? peak : Math.sqrt(2.0 * a1 * distanceIn);
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "cruise %.1f in/s, start %.0f in/s^2%s, stop %.0f in/s^2%s%s", cruiseInS, startAccelInS2,
                gentleStart ? " (gentle)" : "", endDecelInS2, gentleStop ? " (gentle)" : "",
                hasZones() ? ", " + zoneCapInS.length + " speed zone(s)" : "");
    }
}
