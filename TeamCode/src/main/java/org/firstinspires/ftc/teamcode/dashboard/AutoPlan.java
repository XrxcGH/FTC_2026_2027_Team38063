package org.firstinspires.ftc.teamcode.dashboard;

import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;
import com.kinetic.RoutePlan;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;

/**
 * One autonomous route as a Kinetic {@link RoutePlan} ("Field/Auto") for the dashboard's Field widget, plus the table from
 * the executor's step index to the plan step to highlight. INTAKE, SHOOT and PARK get a "drive" step for the move to their
 * pose, then the action. Times come from the route analysis. Inches, route alliance's frame. Pure Java: PC unit tested.
 */
public final class AutoPlan {
    /** Inches between the points sent for a drive leg. */
    public static final double SAMPLE_IN = 2.0;
    /** Upper bound on points sent for one leg. */
    public static final int MAX_POINTS = 200;
    /** A move shorter than this (in; a turn in place) gets no drive step. */
    private static final double MIN_APPROACH_IN = 0.5;

    /** The plan, ready to {@link RoutePlan#send()}. */
    public final RoutePlan plan;
    /** Route step index to the plan index of its action (or its drive leg). */
    private final int[] mainIndex;
    /** Route step index to the plan index of its approach drive, or -1 if it has none. */
    private final int[] approachIndex;
    /** Plan index of the final {@code end} step. */
    private final int endIndex;

    private AutoPlan(RoutePlan plan, int[] mainIndex, int[] approachIndex, int endIndex) {
        this.plan = plan;
        this.mainIndex = mainIndex;
        this.approachIndex = approachIndex;
        this.endIndex = endIndex;
    }

    /**
     * Builds the plan. {@code topic} is the name under "Field/" (e.g. "Auto"), {@code a} is in {@code alliance}'s frame,
     * {@code issues} are the checker's findings (null = none).
     */
    public static AutoPlan of(String topic, RouteAnalysis a, List<Issue> issues, Alliance alliance) {
        RoutePlan p = Kinetic.route(topic, "pedro");   // our points are in Pedro's frame, whatever the global frame is
        List<RouteAnalysis.StepInfo> infos = a.steps();
        int[] main = new int[infos.size()];
        int[] approach = new int[infos.size()];
        p.name(a.route().title()).id(a.route().id()).alliance(alliance == null ? null : alliance.name())
                .totalSec(a.totalSeconds());
        boolean red = alliance == Alliance.RED;
        for (int i = 0; i < infos.size(); i++) {
            // a step only for "no tip seen" is drawn as the no-tip run plays it: the full plan skips it (no move, no time)
            RouteAnalysis.StepInfo info = a.stepAsPlayed(i);
            approach[i] = -1;
            boolean error = hasError(issues, info.index);
            String note = note(info, issues, red);
            if (a.route().giveUpOnly(i)) {
                note = "Only if no tip is seen: times of the no-tip run" + (note == null ? "" : ". " + note);
            }
            double approachSec = Double.NaN;      // planned move time (s), if the step has one
            switch (info.step.kind()) {
                case START: {
                    Pose2 s = info.to;
                    p.start(s.x, s.y, s.heading);
                    break;
                }
                case DRIVE: {
                    Step.Drive d = (Step.Drive) info.step;
                    String label = (d.label().isEmpty() ? "Drive to " + xy(info.to.x, info.to.y) : d.label()) + noTip(a, info);
                    p.drive(sample(info.path != null ? info.path : DrivePath.straight(info.from, info.to)), label);
                    break;
                }
                case INTAKE: {
                    Step.Intake in = (Step.Intake) info.step;
                    // move time = step time minus the pick-up (FLOWER: shovel out, straight in, wait, out; GARDEN, floor: straight in, dwell or GARDEN wiggle, out)
                    approachSec = info.durationSec - (info.collect != null || info.straightPickup != null ? info.pickupSec : in.dwellSec());
                    approach[i] = addApproach(p, info, lineUpLabel(info, in), approachSec);
                    Pose2 stance = info.collect != null ? info.collect.collected : in.robotPose();
                    if (stance == null) {
                        stance = info.to;
                    }
                    String source = info.sourceName != null ? info.sourceName : in.source().name();
                    Point2 t = in.target();
                    p.intake(stance.x, stance.y, stance.heading, t.x, t.y, in.expectedCount(),
                            "Intake " + source + " (+" + in.expectedCount() + ")" + (info.straightPickup != null ? ": straight in, intake on"
                                    + (info.straightPickup.wiggles > 0 ? ", at the wall back " + inches(info.straightPickup.wiggleBackIn) + " in and in again"
                                    + (info.straightPickup.wiggles > 1 ? " x" + info.straightPickup.wiggles : "") : "") : ""));
                    break;
                }
                case SHOOT: {
                    Step.Shoot sh = (Step.Shoot) info.step;
                    approachSec = Double.isNaN(info.launchSec) ? Double.NaN
                            : info.launchSec - info.confirmWaitSec - info.startSec;
                    approach[i] = addApproach(p, info, "Move to the shooting pose", approachSec);
                    if (approach[i] >= 0 && info.shootPoseIsNominal) {
                        p.nominal();   // the solver picks the real pose at run time
                    }
                    Pose2 pose = info.shootPose != null ? info.shootPose : info.to;
                    Point2 aim = info.targetSide != null ? RouteShotGeometry.aimPoint(a.field().cell(info.targetSide))
                            : new Point2(pose.x, pose.y);
                    p.score(pose.x, pose.y, pose.heading, aim.x, aim.y, sh.count(),
                            "Shoot " + sh.count() + " at the " + sh.target()
                                    + (sh.target().isUpCell() && info.targetSide != null ? " (" + info.targetSide + ")" : "") + noTip(a, info));
                    if (info.shootPoseIsNominal) {
                        p.nominal();
                    }
                    break;
                }
                case WAIT:
                case WAIT_FOR_TIP: {
                    Pose2 w = info.to;
                    p.waitAt(w.x, w.y, w.heading, info.durationSec);
                    break;
                }
                case PARK: {
                    approachSec = info.durationSec;
                    approach[i] = addApproach(p, info, "Move to the park pose", approachSec);
                    Pose2 k = ((Step.Park) info.step).pose();
                    p.park(k.x, k.y, k.heading);
                    break;
                }
                default:
                    // unknown step kind: a labeled pin keeps the step numbers in line
                    p.marker(info.to.x, info.to.y, info.step.kind().name());
                    break;
            }
            // the action starts when its move ends, so the two do not overlap in time
            double t0 = approach[i] >= 0 && validSec(approachSec) ? info.startSec + approachSec : info.startSec;
            p.times(t0, info.endSec());
            if (error) {
                p.error();
            }
            p.note(note);
            main[i] = p.size() - 1;
        }
        Pose2 end = a.endPose();
        p.end(end.x, end.y, end.heading).times(a.totalSeconds(), a.totalSeconds());
        return new AutoPlan(p, main, approach, p.size() - 1);
    }

    /** The label of the move before an INTAKE: to the FLOWER collect spot, or to the line-up in front of the GARDEN or floor POLLEN. */
    private static String lineUpLabel(RouteAnalysis.StepInfo info, Step.Intake in) {
        if (info.collect != null) {
            return "Line up at the FLOWER";
        }
        return in.source() == IntakeSource.GARDEN ? "Line up in front of the GARDEN" : "Line up in front of the POLLEN";
    }

    /** Adds the approach drive of an INTAKE, SHOOT, or PARK step; returns its plan index, or -1 if there is none. */
    private static int addApproach(RoutePlan p, RouteAnalysis.StepInfo info, String label, double seconds) {
        DrivePath leg = info.approach;
        if (leg == null || leg.length() < MIN_APPROACH_IN) {
            return -1;
        }
        p.drive(sample(leg), label);
        if (validSec(seconds)) {
            p.times(info.startSec, info.startSec + seconds);
        }
        return p.size() - 1;
    }

    /** True for a usable planned duration: finite and not negative. */
    private static boolean validSec(double seconds) {
        return !Double.isNaN(seconds) && !Double.isInfinite(seconds) && seconds >= 0.0;
    }

    /** True if the route checker found an ERROR at this route step. */
    private static boolean hasError(List<Issue> issues, int stepIndex) {
        if (issues == null) {
            return false;
        }
        for (Issue i : issues) {
            if (i != null && i.isError() && i.stepIndex == stepIndex) {
                return true;
            }
        }
        return false;
    }

    /**
     * Tooltip: what a WAIT_FOR_TIP waits for, the route's note (RED words, so BLUE leaves it out), and checker ERRORs.
     * Null if there is nothing to say.
     */
    private static String note(RouteAnalysis.StepInfo info, List<Issue> issues, boolean red) {
        StringBuilder s = new StringBuilder();
        if (info.step instanceof Step.WaitForTip) {
            s.append("Waits for the partner's HIVE tip; gives up at ")
                    .append(String.format(Locale.ROOT, "%.1f", ((Step.WaitForTip) info.step).giveUpSec())).append(" s");
        }
        if (red && !info.step.note().isEmpty()) {
            s.append(s.length() == 0 ? "" : ". ").append(info.step.note());
        }
        if (issues != null) {
            for (Issue i : issues) {
                if (i != null && i.isError() && i.stepIndex == info.index) {
                    s.append(s.length() == 0 ? "" : ". ").append("ERROR: ").append(i.message);
                }
            }
        }
        return s.length() == 0 ? null : s.toString();
    }

    /** A leg as [x0, y0, x1, y1, ...], one point every {@link #SAMPLE_IN} inches (2 to {@link #MAX_POINTS} points). */
    public static double[] sample(DrivePath leg) {
        double length = leg.length();
        int n = (int) Math.min(MAX_POINTS, Math.max(2, Math.ceil(length / SAMPLE_IN) + 1));
        double[] xy = new double[n * 2];
        for (int i = 0; i < n; i++) {
            Point2 q = leg.pointAt(length * i / (n - 1));
            xy[2 * i] = q.x;
            xy[2 * i + 1] = q.y;
        }
        return xy;
    }

    /** " (only if no tip)" for a step that runs only with no tip seen (drawn as the no-tip run plays it), else "". */
    private static String noTip(RouteAnalysis a, RouteAnalysis.StepInfo info) {
        return a.route().giveUpOnly(info.index) ? " (only if no tip)" : "";
    }

    private static String xy(double x, double y) {
        return String.format(Locale.ROOT, "(%.0f, %.0f)", x, y);
    }

    /**
     * Plan step to highlight for route step {@code routeIndex}: its move while MOVING, PARKING or a LINE_UP, else its
     * action; {@code end} when FINISHED; {@code start} in START. STOPPED keeps its step. -1 for a negative index.
     */
    public int planIndex(int routeIndex, RouteExecutor.Phase phase) {
        if (routeIndex < 0) {
            return -1;
        }
        if (routeIndex >= mainIndex.length || phase == RouteExecutor.Phase.FINISHED) {
            return endIndex;
        }
        if (phase == RouteExecutor.Phase.START) {
            // first loop: the index is already on step 1, but it has not begun
            return mainIndex[0];
        }
        // PARKING: a PARK step is only the drive to its pose
        boolean approaching = phase == RouteExecutor.Phase.MOVING || phase == RouteExecutor.Phase.FLOWER_LINE_UP
                || phase == RouteExecutor.Phase.INTAKE_LINE_UP || phase == RouteExecutor.Phase.PARKING;
        return approaching && approachIndex[routeIndex] >= 0 ? approachIndex[routeIndex] : mainIndex[routeIndex];
    }

    /** Plan index of the action (or drive leg) of route step {@code routeIndex}; -1 if out of range. */
    public int mainIndex(int routeIndex) {
        return routeIndex >= 0 && routeIndex < mainIndex.length ? mainIndex[routeIndex] : -1;
    }

    /** Plan index of the approach drive of route step {@code routeIndex}; -1 if it has none. */
    public int approachIndex(int routeIndex) {
        return routeIndex >= 0 && routeIndex < approachIndex.length ? approachIndex[routeIndex] : -1;
    }

    /** Plan index of the final {@code end} step. */
    public int endIndex() {
        return endIndex;
    }

    /** A distance (in) as text: "6" when whole, else one decimal ("6.5"). */
    private static String inches(double in) {
        return Math.abs(in - Math.rint(in)) < 0.05 ? String.format(Locale.ROOT, "%.0f", in) : String.format(Locale.ROOT, "%.1f", in);
    }
}
