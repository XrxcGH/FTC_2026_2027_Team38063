package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayDeque;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The seating on the FLOWER collect spot ({@link FlowerSeat}) on a drive like the real one (speeds lag, the pose is 3 loops old, small
 * powers do nothing, a strafe turns the robot). Robot report (2026-12-09): the old FLOWER drive in moved back and forth and never lined up.
 */
public class FlowerSeatLoopSimTest {
    private static final double DT = 0.02;
    private static final int LAG_LOOPS = 3;
    private static final double TAU_SEC = 0.15;
    private static final double WHEEL_DEADZONE = 0.06;
    private static final double STRAFE_YAW = 0.01;
    private static final double TOP_TURN_RAD_S = 5.0;

    /** A seating rule (FlowerSeat's). */
    private interface Law {
        double[] power(double now, Pose2 pose, Pose2 target, double tol);
        boolean seated(Pose2 pose, Pose2 target, double tol);
    }

    /** Result: seconds until seated (NaN = never in 4 s), inches driven, and the speed (in/s) when seated. */
    private static double[] seat(Law law, double shortIn, double sideIn, double headingDeg, double speedInS, double topForward, double topStrafe) {
        Pose2 target = new Pose2(70.0, 10.0, -Math.PI / 2);
        double h = target.heading + Math.toRadians(headingDeg);
        // the robot stands shortIn behind the target along its heading and sideIn to its left, still driving in at speedInS
        double x = target.x - shortIn * Math.cos(target.heading) - sideIn * Math.sin(target.heading);
        double y = target.y - shortIn * Math.sin(target.heading) + sideIn * Math.cos(target.heading);
        double vf = speedInS;
        double vl = 0.0;
        double w = 0.0;
        ArrayDeque<Pose2> seen = new ArrayDeque<Pose2>();
        for (int i = 0; i <= LAG_LOOPS; i++) {
            seen.add(new Pose2(x, y, h));
        }
        double travel = 0.0;
        for (double t = 0.0; t < 4.0; t += DT) {
            Pose2 odo = seen.peekFirst();
            double[] p = law.power(t, odo, target, BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN);
            if (law.seated(odo, target, BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN)) {
                return new double[] {t, travel, Math.hypot(vf, vl)};
            }
            double f = p[0];
            double l = p[1];
            double tn = p[2];
            double[] wheel = {f - l - tn, f + l - tn, f + l + tn, f - l + tn};
            double most = 1.0;
            for (double v : wheel) {
                most = Math.max(most, Math.abs(v));
            }
            for (int k = 0; k < wheel.length; k++) {
                wheel[k] = Math.abs(wheel[k] / most) < WHEEL_DEADZONE ? 0.0 : wheel[k] / most;
            }
            double fe = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) / 4.0;
            double le = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) / 4.0;
            double te = (-wheel[0] - wheel[1] + wheel[2] + wheel[3]) / 4.0;
            vf += (fe * topForward - vf) * DT / TAU_SEC;
            vl += (le * topStrafe - vl) * DT / TAU_SEC;
            w += (te * TOP_TURN_RAD_S + STRAFE_YAW * vl - w) * DT / TAU_SEC;
            double nx = x + (vf * Math.cos(h) - vl * Math.sin(h)) * DT;
            double ny = y + (vf * Math.sin(h) + vl * Math.cos(h)) * DT;
            travel += Math.hypot(nx - x, ny - y);
            x = nx;
            y = ny;
            h = Angles.normalize(h + w * DT);
            seen.addLast(new Pose2(x, y, h));
            seen.pollFirst();
        }
        return new double[] {Double.NaN, travel, Math.hypot(vf, vl)};
    }

    private static Law seatLaw() {
        final FlowerSeat s = new FlowerSeat();
        return new Law() {
            @Override
            public double[] power(double now, Pose2 pose, Pose2 target, double tol) {
                return s.power(now, pose, target, tol);
            }

            @Override
            public boolean seated(Pose2 pose, Pose2 target, double tol) {
                return s.seated();
            }
        };
    }

    /**
     * Situation: the robot 0.6 to 7 in short of the collect spot, 0 to 1.5 in to the side, a few degrees turned, maybe still driving in,
     * on drives of three top speeds.
     * Expected: seated (within the 0.4 in seat tolerance, stopped, square) within 2 s every time, driving little more than the way
     * there (no rocking), and slower than 2.5 in/s when seated (the shovel goes out from rest).
     */
    @Test
    public void theSeatingSettlesOnTheSpotFromRestEveryTime() {
        for (double shortIn : new double[] {0.6, 1.5, 3.0, 4.0, 7.0, -1.0}) {
            for (double sideIn : new double[] {0.0, 0.8, -1.5}) {
                for (double headingDeg : new double[] {0.0, 3.0}) {
                    for (double speed : new double[] {0.0, 8.0}) {
                        for (double top : new double[] {35.0, 50.0, 65.0}) {
                            double[] r = seat(seatLaw(), shortIn, sideIn, headingDeg, speed, top, top * 0.8);
                            String what = String.format(Locale.ROOT, "%.1f in short, %.1f in side, %.0f deg, %.0f in/s, top %.0f: %.2f s, %.1f in driven, %.1f in/s",
                                    shortIn, sideIn, headingDeg, speed, top, r[0], r[1], r[2]);
                            assertFalse(what + ": never seated", Double.isNaN(r[0]));
                            assertTrue(what, r[0] <= 2.0);
                            assertTrue(what + ": rocked", r[1] <= Math.hypot(shortIn, sideIn) + 3.0);
                            assertTrue(what + ": still moving", r[2] < 2.5);
                        }
                    }
                }
            }
        }
    }
}
