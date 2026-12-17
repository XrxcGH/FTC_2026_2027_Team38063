package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;

/**
 * Checks the route runner settings ({@code AutoPlanning.Run} and the values it uses from other files) for values that cannot work,
 * as {@link ConstantsCheck} does for the rest.
 * Errors stop the Auto Route Picker at INIT; warnings are only shown. Nothing is ever changed.
 * Every one-setting error rule here is also the setting's Kinetic range, so Kinetic cannot save a value that stops the auto.
 */
public final class RunSettingsCheck {
    private RunSettingsCheck() {
    }

    /** Runs every check below on the real settings. */
    public static ConstantsCheck.Report run() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        checkMenuButtons(r, Controls.MENU_PREVIOUS_ROUTE_BUTTON, Controls.MENU_NEXT_ROUTE_BUTTON,
                Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON,
                Controls.MENU_PREVIOUS_SET_BUTTON, Controls.MENU_NEXT_SET_BUTTON, Controls.MENU_PARK_SIDE_BUTTON);
        checkMoves(r, AutoPlanning.Run.ARRIVE_POS_TOL_IN, AutoPlanning.Run.ARRIVE_LOOSE_IN, AutoPlanning.Run.ARRIVE_SPEED_IN_S,
                AutoPlanning.Run.ARRIVE_LOOSE_STILL_SEC, AutoPlanning.Run.TURN_DONE_DEG, AutoPlanning.Run.PRE_TURN_MIN_DEG,
                AutoPlanning.Run.TURN_TIMEOUT_SEC, AutoPlanning.Run.MOVE_TIMEOUT_SPEED_IN_S);
        checkGentleArrival(r, AutoPlanning.Run.ARRIVE_SPEED_GENTLE_IN_S);
        checkFlowerTolerances(r, AutoPlanning.Run.FLOWER_LINEUP_TOL_IN);
        checkShootStep(r, AutoPlanning.Run.SHOOT_STEP_TIMEOUT_SEC, BioBuzzConstants.Shooter.VOLLEY_MAX_SEC, AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC);
        checkOdometry(r, AutoPlanning.Run.START_POSE_TOL_IN, AutoPlanning.Run.START_POSE_TOL_DEG, AutoPlanning.Run.START_POSE_CONFIRM_SEC,
                AutoPlanning.Run.ODOMETRY_FAULT_LOOPS, AutoPlanning.Run.PLAY_GRACE_SEC);
        checkParkMargins(r, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC, AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC, AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC,
                AutoPlanning.Run.PARK_GUARD_TIME_FACTOR);
        checkLinearTurn(r, AutoPlanning.Run.LINEAR_TURN_DONE_SHARE);
        return r;
    }

    /** The seven INIT menu buttons (route, alliance, set, park side) must all be different buttons. A, Menu or the Xbox button is only a warning. */
    static void checkMenuButtons(ConstantsCheck.Report r, Button previous, Button next, Button red, Button blue,
                                 Button previousSet, Button nextSet, Button parkSide) {
        Button[] all = {previous, next, red, blue, previousSet, nextSet, parkSide};
        String[] names = {"MENU_PREVIOUS_ROUTE_BUTTON", "MENU_NEXT_ROUTE_BUTTON", "ALLIANCE_RED_BUTTON", "ALLIANCE_BLUE_BUTTON",
                "MENU_PREVIOUS_SET_BUTTON", "MENU_NEXT_SET_BUTTON", "MENU_PARK_SIDE_BUTTON"};
        for (int i = 0; i < all.length; i++) {
            // The driver presses Menu + A at INIT to pair gamepad 1, so these buttons would also change the menu.
            if (all[i] == Button.A || all[i] == Button.START || all[i] == Button.GUIDE) {
                r.warnings.add("Controls." + names[i] + " is " + all[i].label() + ": Menu + A assigns gamepad 1 and would also press it.");
            }
            for (int j = i + 1; j < all.length; j++) {
                if (all[i] == all[j]) {
                    r.errors.add("Controls." + names[i] + " and Controls." + names[j] + " are both " + all[i] + ": one button cannot do two things in the INIT menu.");
                }
            }
        }
    }

    /** Tolerances and time-outs of a move: positive, in a sensible order. */
    static void checkMoves(ConstantsCheck.Report r, double posTolIn, double looseIn, double speedInS, double looseStillSec, double turnDoneDeg,
                           double preTurnMinDeg, double turnTimeoutSec, double timeoutSpeedInS) {
        if (!(posTolIn > 0.0) || !(speedInS > 0.0) || !(turnDoneDeg > 0.0) || !(looseStillSec > 0.0)) {
            r.errors.add("AutoPlanning.Run.ARRIVE_POS_TOL_IN, ARRIVE_SPEED_IN_S, ARRIVE_LOOSE_STILL_SEC and TURN_DONE_DEG must all be above 0, or a move could never count as arrived.");
        }
        if (looseIn < posTolIn) {
            r.errors.add("AutoPlanning.Run.ARRIVE_LOOSE_IN (" + looseIn + " in) must be at least AutoPlanning.Run.ARRIVE_POS_TOL_IN (" + posTolIn + " in): it is the looser of the two.");
        }
        if (preTurnMinDeg <= turnDoneDeg) {
            r.errors.add("AutoPlanning.Run.PRE_TURN_MIN_DEG (" + preTurnMinDeg + ") must be more than AutoPlanning.Run.TURN_DONE_DEG ("
                    + turnDoneDeg + "): a turn that is finished must not be big enough to start another one.");
        }
        if (!(turnTimeoutSec > 0.0) || !(timeoutSpeedInS > 0.0)) {
            r.errors.add("AutoPlanning.Run.TURN_TIMEOUT_SEC and AutoPlanning.Run.MOVE_TIMEOUT_SPEED_IN_S must be above 0: a move that is stuck must give up some day.");
        }
    }

    /** The slower arrival speed of a gentle-stop leg (in/s) must be above 0, or that leg could never count as arrived. */
    static void checkGentleArrival(ConstantsCheck.Report r, double gentleSpeedInS) {
        if (!(gentleSpeedInS > 0.0)) {
            r.errors.add("AutoPlanning.Run.ARRIVE_SPEED_GENTLE_IN_S (" + gentleSpeedInS + ") must be above 0, or a gentle-stop leg could never count as arrived.");
        }
    }

    /** The FLOWER collect spot tolerance must be positive. */
    static void checkFlowerTolerances(ConstantsCheck.Report r, double lineUpTolIn) {
        if (!(lineUpTolIn > 0.0)) {
            r.errors.add("AutoPlanning.Run.FLOWER_LINEUP_TOL_IN must be above 0.");
        }
    }

    /** A shoot step must last at least the longest volley plus the spin-up wait. */
    static void checkShootStep(ConstantsCheck.Report r, double stepTimeoutSec, double volleyMaxSec, double spinupTimeoutSec) {
        if (!(stepTimeoutSec > 0.0)) {
            r.errors.add("AutoPlanning.Run.SHOOT_STEP_TIMEOUT_SEC must be above 0.");
        } else if (stepTimeoutSec < volleyMaxSec + spinupTimeoutSec) {
            r.warnings.add("AutoPlanning.Run.SHOOT_STEP_TIMEOUT_SEC (" + stepTimeoutSec + " s) is shorter than Shooter.VOLLEY_MAX_SEC + AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC ("
                    + (volleyMaxSec + spinupTimeoutSec) + " s): a slow volley could be cut off by the step time-out before the shooting sequence's own limits.");
        }
    }

    /**
     * The park margins (s) are 0 to 2 (0 = the plan's own times): the two run-time spares and the plans' tip-wait margin. The park
     * guard's time factor is 1 to 2 (1 = the plan's model; below 1 it would think the drive to PARK is faster than planned and leave too late).
     */
    static void checkParkMargins(ConstantsCheck.Report r, double guardMarginSec, double lateVolleyRunMarginSec, double lateVolleyPlanMarginSec,
                                 double guardTimeFactor) {
        if (!(guardMarginSec >= 0.0 && guardMarginSec <= 2.0)) {
            r.errors.add("AutoPlanning.Run.PARK_GUARD_MARGIN_SEC (" + guardMarginSec + " s) must be 0 to 2 s: how much earlier the park guard leaves for PARK.");
        }
        if (!(lateVolleyRunMarginSec >= 0.0 && lateVolleyRunMarginSec <= 2.0)) {
            r.errors.add("AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC (" + lateVolleyRunMarginSec + " s) must be 0 to 2 s: the time the runner keeps for PARK after a late volley or collect.");
        }
        if (!(lateVolleyPlanMarginSec >= 0.0 && lateVolleyPlanMarginSec <= 2.0)) {
            r.errors.add("AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC (" + lateVolleyPlanMarginSec + " s) must be 0 to 2 s: the time the plans' tip waits keep for PARK.");
        }
        if (!(guardTimeFactor >= 1.0 && guardTimeFactor <= 2.0)) {
            r.errors.add("AutoPlanning.Run.PARK_GUARD_TIME_FACTOR (" + guardTimeFactor + ") must be 1 to 2: below 1 the park guard would leave for PARK too late.");
        }
    }

    /** Smallest LINEAR turn share allowed (0-1), the same as its Kinetic min. */
    private static final double LINEAR_TURN_DONE_SHARE_MIN = 0.3;

    /** The LINEAR turn share is 0.3 to 1. The routes are only checked at 1, so any other value is a warning. */
    static void checkLinearTurn(ConstantsCheck.Report r, double turnDoneShare) {
        if (!(turnDoneShare >= LINEAR_TURN_DONE_SHARE_MIN && turnDoneShare <= 1.0)) {
            r.errors.add("AutoPlanning.Run.LINEAR_TURN_DONE_SHARE (" + turnDoneShare + ") must be " + LINEAR_TURN_DONE_SHARE_MIN + " to 1: the share of a LINEAR leg that does its turn.");
        } else if (turnDoneShare != 1.0) {
            r.warnings.add("AutoPlanning.Run.LINEAR_TURN_DONE_SHARE is " + turnDoneShare + ": the routes are only checked at 1, so a route may hit a wall or a FLOWER.");
        }
    }

    /**
     * The odometry and camera checks must be able to pass and to trip: every value above 0. The start pose tolerances and the
     * fault loops also have a fixed cap (AutoPlanning.Run ..._MAX), or a dead Pinpoint could pass the check or drive too long.
     */
    static void checkOdometry(ConstantsCheck.Report r, double startTolIn, double startTolDeg, double confirmSec, int faultLoops, double playGraceSec) {
        if (!(startTolIn > 0.0) || !(startTolDeg > 0.0) || !(confirmSec > 0.0) || faultLoops < 1 || playGraceSec < 0.0) {
            r.errors.add("AutoPlanning.Run.START_POSE_TOL_IN, START_POSE_TOL_DEG, START_POSE_CONFIRM_SEC and ODOMETRY_FAULT_LOOPS must be above 0,"
                    + " and PLAY_GRACE_SEC 0 or more.");
        }
        if (startTolIn > AutoPlanning.Run.START_POSE_TOL_IN_MAX) {
            r.errors.add("AutoPlanning.Run.START_POSE_TOL_IN (" + startTolIn + " in) must be at most " + AutoPlanning.Run.START_POSE_TOL_IN_MAX
                    + " in: a bigger tolerance would accept a start pose the Pinpoint did not take.");
        }
        if (startTolDeg > AutoPlanning.Run.START_POSE_TOL_DEG_MAX) {
            r.errors.add("AutoPlanning.Run.START_POSE_TOL_DEG (" + startTolDeg + " deg) must be at most " + AutoPlanning.Run.START_POSE_TOL_DEG_MAX
                    + " deg: a bigger tolerance would accept a start pose the Pinpoint did not take.");
        }
        if (playGraceSec > AutoPlanning.Run.PLAY_GRACE_SEC_MAX) {
            r.errors.add("AutoPlanning.Run.PLAY_GRACE_SEC (" + playGraceSec + " s) must be at most " + AutoPlanning.Run.PLAY_GRACE_SEC_MAX
                    + " s: a longer grace would accept a camera or Pinpoint that failed long before PLAY.");
        }
        if (faultLoops > AutoPlanning.Run.ODOMETRY_FAULT_LOOPS_MAX) {
            r.errors.add("AutoPlanning.Run.ODOMETRY_FAULT_LOOPS (" + faultLoops + ") must be at most " + AutoPlanning.Run.ODOMETRY_FAULT_LOOPS_MAX
                    + ": more bad loops would let a dead Pinpoint drive the robot longer.");
        }
    }
}
