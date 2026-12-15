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
                Controls.MENU_PREVIOUS_SET_BUTTON, Controls.MENU_NEXT_SET_BUTTON);
        checkMoves(r, AutoPlanning.Run.ARRIVE_POS_TOL_IN, AutoPlanning.Run.ARRIVE_LOOSE_IN, AutoPlanning.Run.ARRIVE_SPEED_IN_S,
                AutoPlanning.Run.ARRIVE_LOOSE_STILL_SEC, AutoPlanning.Run.TURN_DONE_DEG, AutoPlanning.Run.PRE_TURN_MIN_DEG,
                AutoPlanning.Run.TURN_TIMEOUT_SEC, AutoPlanning.Run.MOVE_TIMEOUT_SPEED_IN_S);
        checkGentleArrival(r, AutoPlanning.Run.ARRIVE_SPEED_GENTLE_IN_S);
        checkFlowerTolerances(r, AutoPlanning.Run.FLOWER_LINEUP_TOL_IN, AutoPlanning.Run.FLOWER_START_TOL_IN);
        checkShootStep(r, AutoPlanning.Run.SHOOT_STEP_TIMEOUT_SEC, BioBuzzConstants.Shooter.VOLLEY_MAX_SEC, AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC);
        checkOdometry(r, AutoPlanning.Run.START_POSE_TOL_IN, AutoPlanning.Run.START_POSE_TOL_DEG, AutoPlanning.Run.START_POSE_CONFIRM_SEC,
                AutoPlanning.Run.ODOMETRY_FAULT_LOOPS, AutoPlanning.Run.PLAY_GRACE_SEC);
        return r;
    }

    /** The six INIT menu buttons (route, alliance, set) must all be different buttons. A, Menu or the Xbox button is only a warning. */
    static void checkMenuButtons(ConstantsCheck.Report r, Button previous, Button next, Button red, Button blue,
                                 Button previousSet, Button nextSet) {
        Button[] all = {previous, next, red, blue, previousSet, nextSet};
        String[] names = {"MENU_PREVIOUS_ROUTE_BUTTON", "MENU_NEXT_ROUTE_BUTTON", "ALLIANCE_RED_BUTTON", "ALLIANCE_BLUE_BUTTON",
                "MENU_PREVIOUS_SET_BUTTON", "MENU_NEXT_SET_BUTTON"};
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

    /** The FLOWER tolerances must be positive. */
    static void checkFlowerTolerances(ConstantsCheck.Report r, double lineUpTolIn, double startTolIn) {
        if (!(lineUpTolIn > 0.0) || !(startTolIn > 0.0)) {
            r.errors.add("AutoPlanning.Run.FLOWER_LINEUP_TOL_IN and AutoPlanning.Run.FLOWER_START_TOL_IN must be above 0.");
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
