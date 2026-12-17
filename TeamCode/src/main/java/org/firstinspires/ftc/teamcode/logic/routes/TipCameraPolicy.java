package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * INIT check of the Auto Route Picker ({@link #atInit}): with no working Limelight, tip-dependent volleys are skipped (no camera, no shot).
 * No tip needed: OK. The PARTNER shoots the first tip ({@link FirstTip#PARTNER}): REFUSE. Our own later volleys depend on a tip: WARN.
 */
public final class TipCameraPolicy {
    private TipCameraPolicy() {
    }

    /** How serious it is that the camera is not working, for this route. */
    public enum Verdict {
        /** Nothing to say: the camera works, or the route does not need it. */
        OK,
        /** The route can still be run but loses its tip-dependent volleys: show the reason on the Driver Station. */
        WARN,
        /** The route must not be run: it exists for a volley that cannot happen without the camera. */
        REFUSE
    }

    /** The picker's finding: how serious, and the plain-words message for the Driver Station. */
    public static final class Finding {
        public final Verdict verdict;
        public final String message;

        Finding(Verdict verdict, String message) {
            this.verdict = verdict;
            this.message = message;
        }

        @Override
        public String toString() {
            return verdict + ": " + message;
        }
    }

    /** The finding for {@code route} (either alliance frame) when the camera reports {@code camera}. */
    public static Finding atInit(AutoRoute route, VisionFrame.Status camera) {
        RouteAnalysis a = route.analyze();
        if (!a.dependsOnTipConfirmation()) {
            return new Finding(Verdict.OK, "this route needs no camera for any tip: it only fires at the cell that is UP from the start");
        }
        if (camera == VisionFrame.Status.OK) {
            return new Finding(Verdict.OK, "the camera works: the volley after the tip waits until it has seen the HIVE tipped, never for a time");
        }
        RouteAnalysis g = a.giveUpPlan();
        int volleys = a.tipDependentSteps().size();
        // a volley only for "no tip seen" needs the camera too (it must see its cell still UP): without it, that tip is lost as well
        RouteAnalysis.StepInfo noTip = a.noTipVolley();
        if (noTip != null) {
            volleys++;
        }
        int blindPoints = g.points() - (noTip != null && noTip.tipped ? GameRules.TIP_POINTS : 0);
        String volleyText = volleys + " volley" + (volleys == 1 ? "" : "s");
        String lost = "without the camera the robot cannot confirm any tip, so it would leave " + volleyText + " out (no camera, no shot)"
                + (blindPoints < a.points() ? " and claim only " + blindPoints + " of the " + a.points() + " points of this route" : "")
                + " and carry on with the safe steps (LEAVE, PARK)";
        if (route.firstTip() == FirstTip.PARTNER) {
            return new Finding(Verdict.REFUSE, "do not run this route: it shoots after the alliance partner's tip, and " + reason(camera) + ". " + lost
                    + ". Pick a route that does not depend on the camera, or fix the Limelight first");
        }
        return new Finding(Verdict.WARN, "the Limelight is not working (" + reason(camera) + "): " + lost + " (its first tip does not need the camera)");
    }

    /** What is wrong with the camera, in plain words. */
    public static String reason(VisionFrame.Status camera) {
        switch (camera) {
            case NOT_CONNECTED:
                return "the Control Hub cannot reach the Limelight (check its cable and power, and the name in the robot configuration)";
            case NO_RESULT:
                return "the Limelight is connected but has not produced a result yet";
            case STALE:
                return "the Limelight's newest picture is too old to trust";
            case STALLED:
                return "the Limelight's link looks alive but no new picture has arrived for a while";
            case WRONG_PIPELINE:
                return "the Limelight is running a pipeline other than the AprilTag one";
            default:
                return "the camera status is " + camera.name().toLowerCase(Locale.ROOT);
        }
    }
}
