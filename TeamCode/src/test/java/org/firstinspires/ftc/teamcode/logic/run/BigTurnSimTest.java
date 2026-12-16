package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.HeadingMode;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * BIG TURNS WHILE DRIVING (user, 2026-12-05: route 11 stuttered while it turned next to the rear FLOWER). The half turn on the way
 * to the rear shot (routes 11 and 12) was a coin flip: the plan turned one way, the robot the other. Now the leg keeps the planned
 * way, and a leg that turns a lot drives slower so the heading keeps up. On the test robot, both alliances.
 */
public class BigTurnSimTest {
    /** A turn while driving bigger than this (deg) counts as big. */
    private static final double BIG_DEG = 90.0;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** One big-turn leg as driven: planned and driven turn (deg), top turn rate (deg/s), speeds. */
    private static final class Driven {
        final String where;
        final int step;
        final double plannedDeg;
        double turnedDeg;
        double topRateDegS;
        double topSpeed;
        double lowSinceSlowing = Double.POSITIVE_INFINITY;
        boolean slowing;
        boolean dip;
        boolean turnedOnTheSpot;

        Driven(String where, int step, double plannedDeg) {
            this.where = where;
            this.step = step;
            this.plannedDeg = plannedDeg;
        }
    }

    /** Runs a route and returns every LINEAR leg that turns more than {@link #BIG_DEG} while driving. */
    private static List<Driven> bigTurns(AutoRoute r, Alliance al) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.partnerTipAt = r.partnerTipSec();
        List<Driven> out = new ArrayList<Driven>();
        List<Integer> turningSteps = new ArrayList<Integer>();
        DrivePath current = null;
        Driven d = null;
        double lastHeading = w.heading;
        while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
            w.tick();
            int step = w.executor.stepIndex();
            if (w.lastOut.status.phase == RouteExecutor.Phase.TURNING) {
                turningSteps.add(step);
            }
            DriveCommand c = w.lastOut.drive;
            DrivePath leg = c.kind == DriveCommand.Kind.LEG ? c.leg : null;
            if (leg != current) {
                d = null;
                if (leg != null && leg.mode() == HeadingMode.LINEAR && Math.abs(Math.toDegrees(leg.linearTurnRadians())) > BIG_DEG) {
                    DrivePath planned = w.plan.step(step).path;
                    d = new Driven(String.format(Locale.ROOT, "%s %s step %d", r.id(), al, step + 1), step,
                            Math.toDegrees(planned.linearTurnRadians()));
                    out.add(d);
                }
                current = leg;
            }
            if (d != null) {
                double turned = Math.toDegrees(Angles.error(lastHeading, w.heading));
                d.turnedDeg += turned;
                d.topRateDegS = Math.max(d.topRateDegS, Math.abs(turned) / RouteWorld.DT);
                double v = Math.hypot(w.vx, w.vy);
                if (!d.slowing) {
                    d.topSpeed = Math.max(d.topSpeed, v);
                    d.slowing = v < d.topSpeed - 1.0;
                }
                if (d.slowing) {
                    d.dip |= v > d.lowSinceSlowing + 1.0;      // sped up again after slowing down
                    d.lowSinceSlowing = Math.min(d.lowSinceSlowing, v);
                }
            }
            lastHeading = w.heading;
        }
        for (Driven x : out) {
            x.turnedOnTheSpot = turningSteps.contains(x.step);
        }
        return out;
    }

    /** Situation: every route, both alliances. Expected: every big turn while driving goes the planned way (the way the checker swept). */
    @Test
    public void everyBigTurnGoesThePlannedWay() {
        List<String> bad = new ArrayList<String>();
        int seen = 0;
        for (AutoRoute base : RouteCatalog.all()) {
            for (Alliance al : Alliance.values()) {
                for (Driven d : bigTurns(base.forAlliance(al), al)) {
                    seen++;
                    if (Math.signum(d.turnedDeg) != Math.signum(d.plannedDeg) || Math.abs(d.turnedDeg) < 0.5 * Math.abs(d.plannedDeg)) {
                        bad.add(String.format(Locale.ROOT, "%s: planned %.0f deg, turned %.0f deg", d.where, d.plannedDeg, d.turnedDeg));
                    }
                }
            }
        }
        assertTrue("some big turns are checked", seen > 0);
        assertTrue(String.join("\n", bad), bad.isEmpty());
    }

    /**
     * Situation: the half turn to the rear shot next to the rear FLOWER (old route 10), both alliances. Expected: it starts while
     * driving (no turn on the spot), turns the planned way, never faster than Auto.TURN_RATE_DEG_PER_SEC, and its speed only rises and
     * then falls (no dip in the middle).
     */
    @Test
    public void theRearShotTurnIsSmoothAndGoesThePlannedWay() {
        double rate = BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC;
        List<String> bad = new ArrayList<String>();
        StringBuilder report = new StringBuilder();
        // no menu route turns more than 90 deg on one leg since 2026-12-16; the old rear bank route (kept in RemovedRoutes) still does
        for (String id : new String[] {RemovedRoutes.REAR_BANK}) {
            for (Alliance al : Alliance.values()) {
                List<Driven> turns = bigTurns(RemovedRoutes.byId(id).forAlliance(al), al);
                if (turns.size() != 1) {
                    bad.add(id + " " + al + ": expected one big turn, got " + turns.size());
                    continue;
                }
                Driven d = turns.get(0);
                report.append(String.format(Locale.ROOT, "%s: planned %.0f deg, turned %.0f deg, top rate %.0f deg/s, top speed %.1f in/s%n",
                        d.where, d.plannedDeg, d.turnedDeg, d.topRateDegS, d.topSpeed));
                if (d.turnedOnTheSpot) {
                    bad.add(d.where + ": turns on the spot first; it should turn while it drives");
                }
                if (Math.signum(d.turnedDeg) != Math.signum(d.plannedDeg) || Math.abs(d.turnedDeg) < 0.5 * Math.abs(d.plannedDeg)) {
                    bad.add(String.format(Locale.ROOT, "%s: planned %.0f deg, turned %.0f deg", d.where, d.plannedDeg, d.turnedDeg));
                }
                if (d.topRateDegS > rate * 1.05) {
                    bad.add(String.format(Locale.ROOT, "%s: turns at %.0f deg/s, more than %.0f", d.where, d.topRateDegS, rate));
                }
                if (d.dip) {
                    bad.add(d.where + ": the speed dips and rises again in the middle of the turn");
                }
            }
        }
        System.out.print(report);
        assertTrue(String.join("\n", bad), bad.isEmpty());
    }
}
