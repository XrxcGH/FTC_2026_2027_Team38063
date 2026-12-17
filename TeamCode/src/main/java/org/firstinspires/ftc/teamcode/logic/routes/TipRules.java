package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Route checks about a HIVE TIP, all reading one simulation ({@link RouteAnalysis}); {@link RouteValidator} calls {@link #check} per route.
 * Rules: spare POLLEN for NECTAR cells (QA46), G417 volley size and facing, G409 falling POLLEN, partner tip, give-up plan.
 * Being under the HIVE while it tips is allowed (user, 2026-12-05): only the spill zone WHILE the POLLEN fall is checked.
 */
final class TipRules {
    private static final double EPS = 1e-9;

    private TipRules() {
    }

    static void check(RouteAnalysis a, List<Issue> out) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.skipped) {
                continue;       // a step only for "no tip seen": checked with its branch (checkBranch)
            }
            checkVolleyAfterTip(a, info, out);
            checkSpare(info, out);
            checkTarget(a, info, out);
            checkWaitForTip(a, info, out);
        }
        checkPartnerAssumption(a, out);
        checkGiveUpPlan(a, out);
        checkSpill(a, out);
        checkOpponentSpill(a, out);
    }

    /** The checks of the no-tip branch {@code g} (its give-up plan): volley size and facing of the steps that run, and falling POLLEN (G409). */
    static void checkBranch(RouteAnalysis g, List<Issue> out) {
        for (RouteAnalysis.StepInfo info : g.steps()) {
            if (!info.skipped) {
                checkVolleyAfterTip(g, info, out);
                checkSpare(info, out);
                checkTarget(g, info, out);
            }
        }
        checkSpill(g, out);
    }

    private static Issue error(int step, Rule rule, String message) {
        return new Issue(Severity.ERROR, step, rule, message);
    }

    private static Issue warn(int step, Rule rule, String message) {
        return new Issue(Severity.WARN, step, rule, message);
    }

    /** The partner's assumed tip, or null if the route assumes SELF or our own volley tipped first. */
    private static RouteAnalysis.TipEvent partnerEvent(RouteAnalysis a) {
        for (RouteAnalysis.TipEvent e : a.tipEvents()) {
            if (e.byPartner) {
                return e;
            }
        }
        return null;
    }

    /** WARN when POLLEN launch after the tip: a timed volley cannot stop; a camera-gated one stops late. */
    private static void checkVolleyAfterTip(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Shoot) || !info.tipped || info.firedAfterTip <= 0) {
            return;
        }
        Step.Shoot shoot = (Step.Shoot) info.step;
        int count = shoot.count();
        if (!shoot.hasFixedSeconds()) {
            checkGatedVolleyAfterTip(a, info, count, out);
            return;
        }
        out.add(warn(info.index, Rule.SHOOT_TARGET, RouteValidator.describe(info) + ": this volley is TIMED (it feeds for "
                + RouteValidator.sec(shoot.fixedSeconds()) + " whatever happens, it cannot stop when the camera sees the tip) and the HIVE tips with POLLEN "
                + info.tipNeeded + " of the " + count + " (" + info.nectarInCellBefore + " NECTAR in the cell; "
                + TipModel.ruleShort() + "), so the last "
                + info.firedAfterTip + " would be launched into a cell that is already tipping down. FIRST's Q&A QA12 lets you add elements to a HIVE"
                + " that is moving, but G417 allows launching only into an upward-facing CELL, and a launch at a tipping HIVE can stop the TIP (manual 10.5.1)."
                + " Drop launchSeconds() so the volley is gated by the camera (it stops at the tip and keeps the spare), or fire only "
                + info.tipNeeded));
    }

    /**
     * A camera-gated volley stops LATE: the tipping POLLEN is still in the air and the camera needs {@code TIP_STOP_LATENCY_SEC}.
     * WARN: the POLLEN fed meanwhile ({@link TipModel#launchedBeforeTheFeederStops}) go into a swinging cell (manual 10.5.1, QA12).
     */
    private static void checkGatedVolleyAfterTip(RouteAnalysis a, RouteAnalysis.StepInfo info, int count, List<Issue> out) {
        // the feeder stops in time when the latency is below the time between POLLEN minus the flight
        double stopsInTimeBelowSec = a.timePerShotSec() - a.ballFlightSec();
        out.add(warn(info.index, Rule.SHOOT_TARGET, RouteValidator.describe(info) + ": the HIVE tips with POLLEN " + info.tipNeeded + " of the " + count
                + " (" + info.nectarInCellBefore + " NECTAR in the cell; " + TipModel.ruleShort() + "), but the camera cannot stop the feeder at once: the POLLEN that tips"
                + " it is in the air for " + sec2(a.ballFlightSec()) + " and the feeder stops about " + sec2(a.tipStopLatencySec())
                + " after it lands (Auto.TIP_STOP_LATENCY_SEC), while the next POLLEN leaves " + sec2(a.timePerShotSec()) + " after the last. So the next "
                + info.firedAfterTip + " POLLEN will probably be launched into the cell while it swings down (G417: launch only into an UP cell; manual 10.5.1: a launch at a tipping HIVE can stop the TIP;"
                + " QA12 lets you add elements to a HIVE that is moving) and " + (info.firedAfterTip == 1 ? "is" : "are") + " spent: the plan counts "
                + (info.tipNeeded + info.firedAfterTip) + " fired and " + (info.tipSpare - info.firedAfterTip) + " of the spare kept. The spare makes the tip"
                + " reliable; it is not a POLLEN to carry on. Fire only " + info.tipNeeded + " to keep it for sure (no spare then), or measure the real stop time on day one:"
                + " with a latency under " + sec2(stopsInTimeBelowSec) + " the spare stays in the robot"));
    }

    /** Seconds with two decimals (the stop latency would round the wrong way with one). */
    private static String sec2(double seconds) {
        return String.format(Locale.ROOT, "%.2f s", seconds);
    }

    /** WARN when our volley tips a cell that holds NECTAR with no spare: 3 NECTAR + 3 POLLEN may not tip (QA46). Empty cells: no spare. */
    private static void checkSpare(RouteAnalysis.StepInfo info, List<Issue> out) {
        int margin = TipModel.planningMargin(info.nectarInCellBefore);
        if (!(info.step instanceof Step.Shoot) || !info.tipped || info.tipSpare >= margin) {
            return;
        }
        int count = ((Step.Shoot) info.step).count();
        int planned = info.pollenInCellBefore + count;
        int minimum = TipModel.minimumPollen(info.nectarInCellBefore);
        int wanted = TipModel.planningPollen(info.nectarInCellBefore);
        out.add(warn(info.index, Rule.TIP_MARGIN, RouteValidator.describe(info) + ": the route puts " + planned + " POLLEN into the "
                + info.targetSide + " cell, exactly the " + minimum + " that tip it (" + info.nectarInCellBefore + " NECTAR in the cell), with "
                + "no spare. " + info.nectarInCellBefore + " NECTAR + " + minimum + " POLLEN CAN tip a cell, but whether they do depends on where the NECTAR "
                + "sit and where the POLLEN land. Plan " + wanted + " POLLEN (a spare of " + margin
                + " for a cell that holds NECTAR, AutoPlanning.Checker.TIP_PLANNING_MARGIN_POLLEN)" + (info.pollenBefore < wanted - info.pollenInCellBefore
                ? "; the robot holds only " + info.pollenBefore + " here, so fetch more before this volley" : "")));
    }

    /**
     * G417: never launch into a DOWN cell (WARN; ERROR for a volley only for "no tip seen"). A SHOOT at the cell that comes UP with the PARTNER's tip needs a WAIT_FOR_TIP
     * that lasts until the tip is confirmed (else ERROR).
     */
    private static void checkTarget(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Shoot)) {
            return;
        }
        RouteAnalysis.TipEvent partner = partnerEvent(a);
        if (partner != null && info.targetSide == partner.newUpSide) {
            // The cell that only comes UP with the partner's tip: the robot must SEE it up before it shoots, never go by a time.
            int waitIndex = lastWaitBefore(a, info.index);
            // The wait must last until the tip is CONFIRMED (tip plus the camera settle time).
            double confirmed = a.partnerTipConfirmedSec();
            if (waitIndex < 0) {
                out.add(error(info.index, Rule.SHOOT_TARGET, noWaitMessage(info, partner)));
            } else if (a.step(waitIndex).endSec() < confirmed - EPS || info.launchSec < confirmed - EPS) {
                out.add(error(info.index, Rule.SHOOT_TARGET, waitEndsTooEarlyMessage(a, info, partner, waitIndex)));
            }
            return;
        }
        if (!info.targetWasUp) {
            Side upNow = info.targetSide.opposite();      // a HIVE has two cells, so the other one is the UP one
            String message = RouteValidator.describe(info) + ": fires at the " + info.targetSide
                    + " cell, but at this point the " + upNow + " cell is the UP one; launching into a cell that faces"
                    + " down is a G417 violation";
            if (a.route().giveUpOnly(info.index)) {
                // a volley only for "no tip seen" fires only after the camera sees its cell UP: aimed at a DOWN cell it never fires (ERROR)
                out.add(error(info.index, Rule.SHOOT_TARGET, message + ". This volley runs only when no tip is seen and fires only after"
                        + " the camera sees its cell UP, so it would never fire: aim it at the " + upNow + " cell"));
            } else {
                out.add(warn(info.index, Rule.SHOOT_TARGET, message));
            }
        } else if (partner != null && info.targetSide == partner.releasingSide && info.launchSec < partner.timeSec - EPS
                && info.endSec() > partner.timeSec + EPS) {
            out.add(warn(info.index, Rule.SHOOT_TARGET, RouteValidator.describe(info) + ": the volley at the "
                    + info.targetSide + " cell starts at " + RouteValidator.sec(info.launchSec) + " and is still firing at "
                    + RouteValidator.sec(info.endSec()) + ", but the partner is assumed to tip that cell at "
                    + RouteValidator.sec(partner.timeSec) + "; launching at a cell that is tipping down may stop the TIP"
                    + " (G417: launch only into an UP cell; manual 10.5.1)"));
        }
    }

    /** Index of the last WAIT_FOR_TIP before step {@code index}, or -1 if none. */
    private static int lastWaitBefore(RouteAnalysis a, int index) {
        int waitIndex = -1;
        for (int i = 0; i < index; i++) {
            if (a.step(i).step.kind() == StepKind.WAIT_FOR_TIP) {
                waitIndex = i;
            }
        }
        return waitIndex;
    }

    private static String noWaitMessage(RouteAnalysis.StepInfo info, RouteAnalysis.TipEvent partner) {
        return RouteValidator.describe(info) + ": aims at the " + info.targetSide + " cell, which only comes up when the partner's"
                + " tip is done (assumed at " + RouteValidator.sec(partner.timeSec) + "), with no WAIT_FOR_TIP before it. Partner"
                + " teams tip at different times, so the robot shoots at that cell only after its camera has SEEN it UP, never"
                + " because a time has passed (a cell that faces down must not be launched into, G417). Put a WAIT_FOR_TIP"
                + " before this SHOOT";
    }

    private static String waitEndsTooEarlyMessage(RouteAnalysis a, RouteAnalysis.StepInfo info, RouteAnalysis.TipEvent partner,
                                                  int waitIndex) {
        RouteAnalysis.StepInfo wait = a.step(waitIndex);
        return RouteValidator.describe(info) + ": launches into the " + info.targetSide + " cell at "
                + RouteValidator.sec(info.launchSec) + ", but that cell only comes up when the partner's tip is done, assumed at "
                + RouteValidator.sec(partner.timeSec) + " and confirmed " + RouteValidator.sec(a.tipSettleSec())
                + " later (the camera must see the cell steady first), at " + RouteValidator.sec(a.partnerTipConfirmedSec())
                + ", and a cell that faces down must not be launched into (G417). The"
                + " WAIT_FOR_TIP at step " + (waitIndex + 1) + " gives up at " + RouteValidator.sec(wait.endSec())
                + ", before the tip is confirmed (its give-up time is " + RouteValidator.sec(((Step.WaitForTip) wait.step).giveUpSec())
                + "), so the robot would skip this volley: raise the give-up time to at least "
                + RouteValidator.sec(a.partnerTipConfirmedSec()) + " or plan the route for a later tip";
    }

    private static void checkWaitForTip(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.WaitForTip)) {
            return;
        }
        if (!a.partnerTipAssumed()) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": this route assumes that WE shoot the"
                    + " first tip, so there is no partner tip to wait for and the step does nothing in the plan; remove it, or"
                    + " write the route with partnerTipsFirst()"));
            return;
        }
        double giveUp = ((Step.WaitForTip) info.step).giveUpSec();
        if (!Double.isNaN(info.tipWaitSec) && info.endSec() < a.partnerTipConfirmedSec() - EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": gives up at "
                    + RouteValidator.sec(info.endSec()) + ", before the partner's tip assumed at " + RouteValidator.sec(info.tipWaitSec)
                    + " is confirmed (the camera needs " + RouteValidator.sec(a.tipSettleSec()) + " of a steady view after the tip, so "
                    + RouteValidator.sec(a.partnerTipConfirmedSec()) + " at the earliest); the cell it waits for is not known to be up then."
                    + " Raise the give-up time to at least " + RouteValidator.sec(a.partnerTipConfirmedSec())));
        }
        checkGiveUpBranchTime(a, info, giveUp, out);
        if (!Double.isNaN(a.lateAfterSec(info))) {
            checkLateBranchWait(a, info, giveUp, out);
            return;
        }
        double latest = a.latestGiveUpSec(info);
        if (giveUp > latest + EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": gives up at "
                    + RouteValidator.sec(giveUp) + ", but the steps after it take " + RouteValidator.sec(a.totalSeconds() - info.endSec())
                    + " and the route must be over by " + RouteValidator.sec(a.giveUpLimitSec(info))
                    + ", so waiting any later than " + RouteValidator.sec(latest) + " would run past the AUTO limit. Set the"
                    + " give-up time to " + RouteValidator.sec(latest) + " or less"));
        }
    }

    /**
     * A route with steps only for "no tip seen" ({@link AutoRoute#giveUpOnly}): they add a drive and a volley, so the runner gives up
     * by {@link RouteAnalysis#giveUpBranchLatestSec} at the latest. A later give-up time is not what the robot does (WARN), and a
     * switch time after that latest give-up means the late branch never runs (WARN).
     */
    private static void checkGiveUpBranchTime(RouteAnalysis a, RouteAnalysis.StepInfo info, double giveUp, List<Issue> out) {
        double branchLatest = a.giveUpBranchLatestSec(info);
        RouteAnalysis g = a.giveUpPlan();
        if (Double.isNaN(branchLatest) || Double.isInfinite(branchLatest) || g == null) {
            return;
        }
        if (giveUp > branchLatest + EPS) {
            RouteAnalysis.StepInfo gWait = g.step(info.index);
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": gives up at "
                    + RouteValidator.sec(giveUp) + ", but the NO TIP branch after it (its own drive and volley, then the park) takes "
                    + RouteValidator.sec(g.totalSeconds() - gWait.endSec()) + " and the route must be over by " + RouteValidator.sec(g.giveUpLimitSec(gWait))
                    + ", so the robot gives up at " + RouteValidator.sec(branchLatest) + " instead, earlier than the Driver Station and"
                    + " booklet say. Set the give-up time to " + RouteValidator.sec(branchLatest) + " or less"));
        }
        double switchSec = a.lateAfterSec(info);
        if (!Double.isNaN(switchSec) && switchSec >= branchLatest - EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": the switch time " + RouteValidator.sec(switchSec)
                    + " is not before " + RouteValidator.sec(branchLatest) + ", the latest give-up the NO TIP branch allows, so the robot"
                    + " gives up first and the late branch never runs"));
        }
    }

    /**
     * A wait with a LATE branch ({@link RouteAnalysis#latePlan()}): a tip confirmed by the switch time must still let the full plan end by
     * the end of AUTO, the give-up must let the late branch end in time, and the switch must fall between the assumed tip and the give-up.
     */
    private static void checkLateBranchWait(RouteAnalysis a, RouteAnalysis.StepInfo info, double giveUp, List<Issue> out) {
        double switchSec = a.lateAfterSec(info);
        double fullLatest = a.latestGiveUpSec(info);
        if (switchSec > fullLatest + EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": a tip seen at the switch time "
                    + RouteValidator.sec(switchSec) + " still gets the FULL plan, but its steps after the wait take "
                    + RouteValidator.sec(a.totalSeconds() - info.endSec()) + " and the route must be over by " + RouteValidator.sec(a.giveUpLimitSec(info))
                    + ": set the switch time to " + RouteValidator.sec(fullLatest) + " or less"));
        }
        RouteAnalysis late = a.latePlan();
        RouteAnalysis.StepInfo lateWait = late.step(info.index);
        double lateLatest = late.latestGiveUpSec(lateWait);
        if (giveUp > lateLatest + EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": gives up at "
                    + RouteValidator.sec(giveUp) + ", but the LATE branch after it takes " + RouteValidator.sec(late.totalSeconds() - lateWait.endSec())
                    + " and the route must be over by " + RouteValidator.sec(late.giveUpLimitSec(lateWait))
                    + ", so waiting any later than " + RouteValidator.sec(lateLatest) + " would run past the AUTO limit. Set the"
                    + " give-up time to " + RouteValidator.sec(lateLatest) + " or less"));
        }
        if (switchSec >= giveUp - EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": the switch time " + RouteValidator.sec(switchSec)
                    + " is not before the give-up time " + RouteValidator.sec(giveUp) + ", so the late branch never runs"));
        }
        if (!Double.isNaN(info.tipWaitSec) && switchSec < a.partnerTipConfirmedSec() - EPS) {
            out.add(warn(info.index, Rule.TIP_ASSUMPTION, RouteValidator.describe(info) + ": the switch time " + RouteValidator.sec(switchSec)
                    + " is before the assumed tip is confirmed (" + RouteValidator.sec(a.partnerTipConfirmedSec()) + "), so the planned run is the late branch"));
        }
    }

    private static void checkPartnerAssumption(RouteAnalysis a, List<Issue> out) {
        if (!a.partnerTipAssumed()) {
            return;
        }
        checkSlack(a, out);
        if (a.partnerTipVoided()) {
            for (RouteAnalysis.TipEvent e : a.tipEvents()) {
                if (!e.byPartner) {
                    out.add(warn(e.stepIndex, Rule.TIP_ASSUMPTION, RouteValidator.describe(a.step(e.stepIndex))
                            + ": this volley tips the HIVE at " + RouteValidator.sec(e.timeSec) + ", before the partner's tip"
                            + " assumed at " + RouteValidator.sec(a.partnerTipSec()) + ", so the route does not need the partner"
                            + " (and the partner's own volley would then come too late); write it as a route that shoots the"
                            + " first tip itself"));
                    break;
                }
            }
        }
    }

    /** Slack = how late the partner's tip may be, s ({@link RouteAnalysis#partnerTipSlackSec()}); a small one is a WARN. */
    private static void checkSlack(RouteAnalysis a, List<Issue> out) {
        int waitIndex = -1;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip) {
                waitIndex = info.index;
                break;
            }
        }
        double slack = a.partnerTipSlackSec();
        if (waitIndex < 0 || Double.isNaN(slack) || Double.isInfinite(slack) || slack >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC) {
            return;
        }
        RouteAnalysis.StepInfo wait = a.step(waitIndex);
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        String why = giveUp <= a.latestGiveUpSec(wait) ? "the WAIT_FOR_TIP gives up at " + RouteValidator.sec(giveUp)
                : "the steps after the wait take " + RouteValidator.sec(a.totalSeconds() - wait.endSec()) + " and the route must be over by "
                + RouteValidator.sec(a.giveUpLimitSec(wait));
        // a wait with a late branch still parks after a later tip, but without the steps of the full plan
        String slower = Double.isNaN(a.lateAfterSec(wait)) ? "The route only works with a partner that is about as fast as assumed"
                : "A later tip gets the LATE branch (the steps of the full plan are skipped)";
        String verdict = slack < -EPS
                ? "no slack at all: the route does not work even if the partner tips at the assumed time"
                : String.format(Locale.ROOT, "%.1f", Math.max(0.0, slack)) + " s of slack, less than the " + RouteValidator.sec(AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC)
                + " a slower partner needs. " + slower;
        out.add(warn(waitIndex, Rule.TIP_ASSUMPTION, RouteValidator.describe(wait) + ": the partner's tip is assumed at "
                + RouteValidator.sec(a.partnerTipSec()) + ", but the latest tip this route can still use is "
                + RouteValidator.sec(a.latestPartnerTipSec()) + " (" + why + "): " + verdict + "; give up later,"
                + " or make the steps after the wait shorter"));
    }

    /**
     * Plays the route as the robot does if the tip never comes: WAIT_FOR_TIP ends at its give-up time, tip-dependent volleys are skipped.
     * It should still earn the LEAVE and PARK of the normal plan.
     */
    private static void checkGiveUpPlan(RouteAnalysis a, List<Issue> out) {
        RouteAnalysis g = a.giveUpPlan();
        if (g == null) {
            return;
        }
        int last = a.steps().size() - 1;
        int left = a.tipDependentSteps().size();
        String when = "if the tip these " + left + " volley" + (left == 1 ? "" : "s") + " depend" + (left == 1 ? "s" : "") + " on is never confirmed"
                + " (the partner is late or never tips, or the camera is dead) the robot gives up waiting, leaves " + (left == 1 ? "it" : "them")
                + " out (no camera, no shot) and carries on: the route then ";
        // Time: leaving volleys out shortens the route, but steps only for "no tip seen" add a drive and a volley.
        // The give-up time must leave room for them (checkGiveUpBranchTime WARNs if it does not).
        boolean losesLeave = a.leave() && !g.leave();
        boolean losesPark = a.park() && !g.park();
        if (losesLeave || losesPark) {
            String lost = losesLeave && losesPark ? "LEAVE and PARK" : losesLeave ? "LEAVE" : "PARK";
            int points = (losesLeave ? GameRules.LEAVE_POINTS : 0) + (losesPark ? GameRules.PARK_POINTS : 0);
            out.add(warn(last, Rule.TIP_ASSUMPTION, RouteValidator.describe(a.step(last)) + ": " + when + "ends at " + RouteValidator.pose(g.endPose())
                    + " without " + lost + " (" + points + " points) that the normal plan earns. Put the safe steps (the drive off the wall and the"
                    + " PARK) after the volley, so they are done whether or not the tip comes"));
        }
        // G407: the skipped volley leaves POLLEN in the robot, so the robot skips a FLOWER collect after it (it needs an empty robot)
        for (RouteAnalysis.StepInfo gi : g.steps()) {
            boolean flower = gi.step instanceof Step.Intake && ((Step.Intake) gi.step).source() == IntakeSource.FLOWER;
            if (flower && gi.skipped) {
                out.add(warn(gi.index, Rule.CAPACITY_G407, "if the tip is never confirmed, " + RouteValidator.describe(gi)
                        + ": the robot skips this FLOWER collect (it still holds " + gi.pollenBefore + " POLLEN and a collect needs an empty"
                        + " robot, G407), so it gets none of that FLOWER's POLLEN"));
            }
        }
    }

    /**
     * G409 (do not catch): a tipped cell drops its NECTAR and POLLEN into its spill zone ({@code AllianceField.spillZone}). The robot
     * must not be there while they fall: from the tip until {@code TIP_FALL_WINDOW_SEC} later (ERROR). A partner's tip time is when it
     * is DONE tipping, so its window starts {@code TIP_FALL_WINDOW_SEC} earlier (POLLEN may fall during the tipping motion). Once they
     * are on the floor the robot may drive through or around them, and it may be under the HIVE while it tips. The other cell's side is free.
     */
    private static void checkSpill(RouteAnalysis a, List<Issue> out) {
        for (RouteAnalysis.TipEvent tip : a.tipEvents()) {
            Rect zone = a.field().spillZone(a.field().alliance(), tip.releasingSide);
            double from = fallStartSec(tip);
            double to = fallEndSec(tip);
            int last = a.steps().size() - 1;
            boolean lastStepReported = false;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                for (Pose2 p : a.posesDuring(info, from, to)) {
                    if (Footprint.of(p).overlaps(zone)) {
                        out.add(error(info.index, Rule.SPILL_G409, spillMessage(info, tip, zone, p)));
                        lastStepReported |= info.index == last;
                        break;
                    }
                }
            }
            // after the last step the robot stands where the route ended
            if (!lastStepReported && to > a.totalSeconds() + EPS && Footprint.of(a.endPose()).overlaps(zone)) {
                out.add(error(last, Rule.SPILL_G409, spillMessage(a.step(last), tip, zone, a.endPose())));
            }
        }
    }

    /**
     * G409 counts ANY tipped HIVE, the opponent's too, and we do not know when they tip. A WAIT, WAIT_FOR_TIP or the end pose inside
     * one of the opponent HIVE's spill zones is a WARN, not an ERROR: the time is unknown and the G409 box excuses accidental catches.
     */
    private static void checkOpponentSpill(RouteAnalysis a, List<Issue> out) {
        Alliance them = a.field().alliance().opposite();
        int last = a.steps().size() - 1;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            boolean hold = !info.skipped && (info.step instanceof Step.Wait || info.step instanceof Step.WaitForTip);
            if (hold || info.index == last) {
                Pose2 at = info.index == last ? a.endPose() : info.to;
                for (Side side : Side.values()) {
                    Rect zone = a.field().spillZone(them, side);
                    if (Footprint.of(at).overlaps(zone)) {
                        out.add(warn(info.index, Rule.SPILL_G409, RouteValidator.describe(info) + ": the robot "
                                + (info.index == last ? "ends" : "waits") + " at " + RouteValidator.pose(at) + ", inside the spill zone " + zone
                                + " of the OPPONENT's " + side + " cell. If they tip it now, its POLLEN and NECTAR may land on our robot (G409"
                                + " counts any HIVE; an accidental catch is not meant to be penalized). Their tip time is unknown: move the hold"
                                + " out of the zone, or watch it on the field"));
                        break;
                    }
                }
            }
        }
    }

    /**
     * Route time (s) when POLLEN of this tip may start to fall. Our own tip: the tip. A partner's tip: its assumed "done tipping" time
     * less {@code TIP_FALL_WINDOW_SEC}, because POLLEN may already fall while the HIVE swings.
     */
    static double fallStartSec(RouteAnalysis.TipEvent tip) {
        return tip.byPartner ? tip.timeSec - GameRules.TIP_FALL_WINDOW_SEC : tip.timeSec;
    }

    /** Route time (s) when the POLLEN of this tip are all on the floor: the tip plus {@code TIP_FALL_WINDOW_SEC}. */
    static double fallEndSec(RouteAnalysis.TipEvent tip) {
        return tip.timeSec + GameRules.TIP_FALL_WINDOW_SEC;
    }

    private static String spillMessage(RouteAnalysis.StepInfo info, RouteAnalysis.TipEvent tip, Rect zone, Pose2 at) {
        String who = tip.byPartner ? "the partner's assumed tip" : "the HIVE tip of step " + (tip.stepIndex + 1);
        return RouteValidator.describe(info) + ": the robot footprint at " + RouteValidator.pose(at) + " is inside the spill zone of the "
                + tip.releasingSide + " cell " + zone + " while its POLLEN fall: " + who + " at " + RouteValidator.sec(tip.timeSec)
                + ", falling from " + String.format(Locale.ROOT, "%.1f s", fallStartSec(tip)) + " until " + String.format(Locale.ROOT, "%.1f s", fallEndSec(tip)) + " (GameRules.TIP_FALL_WINDOW_SEC = "
                + RouteValidator.sec(GameRules.TIP_FALL_WINDOW_SEC) + ", a guess). The cell drops its NECTAR and POLLEN there (they first touch"
                + " the floor 31 to 35 in out from the HIVE's middle line, and the zone reaches " + String.format(Locale.ROOT, "%.0f", GameRules.TIP_SPILL_REACH_IN)
                + " in) and a robot may not catch or deflect them before they touch the floor (G409). Be out of the zone until "
                + String.format(Locale.ROOT, "%.1f s", fallEndSec(tip)) + "; after that, driving through the balls on the floor is fine";
    }
}
