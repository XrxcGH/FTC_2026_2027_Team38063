package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The wiggle at a FLOWER, one loop at a time: call {@link #update}, drive to the {@link Command#hold} pose.
 * Cycle ({@code press.cycles} times): PUSH_IN (slide the wheel into the ball), HOLD_PUSH, PUSH_BACK (slide back), HOLD_RELEASE.
 * Then RETREAT, also when a push times out. The wiggle RELEASES the FLOWER POLLEN onto the field: the robot takes none, so it runs
 * the same however many POLLEN the robot holds.
 * A slide is done on its SIDEWAYS error only, the same test {@code FlowerSlide} uses to stop the sideways power, so the two always agree.
 */
public final class FlowerWiggleSequence {
    /** Where in the cycle the robot is. */
    public enum Phase {
        /** Sliding sideways toward the ball. */
        PUSH_IN,
        /** Slid in, the wheel pressed on the ball. */
        HOLD_PUSH,
        /** Sliding back to the start pose. */
        PUSH_BACK,
        /** Back at the start pose, waiting for the next POLLEN to drop. */
        HOLD_RELEASE,
        /** The wiggle is over: drive straight back out. */
        RETREAT
    }

    /** What the runner is to do this loop. */
    public static final class Command {
        /** Pose to drive to: the pushed pose, the start pose, or the retreat pose. The heading never changes. */
        public final Pose2 hold;
        /** True while the intake roller should run (for now the roller alone: the corner servos are gone). */
        public final boolean intakeOn;
        /** The phase this command belongs to. */
        public final Phase phase;

        Command(Pose2 hold, boolean intakeOn, Phase phase) {
            this.hold = hold;
            this.intakeOn = intakeOn;
            this.phase = phase;
        }
    }

    /** A push that gets no closer than this (in) for {@link #STALL_SEC} has stopped moving. */
    private static final double PROGRESS_IN = 0.05;
    /** Time (s) with no progress after which a push that touches the ball counts as pressed: the ball did not give, the wheel pressed it. */
    private static final double STALL_SEC = 0.3;

    private final FlowerPress press;
    private final double toleranceIn;
    /** Sideways distance (in) from the pushed pose at which the wheel touches the ball. */
    private final double touchIn;
    /** Closest (in) this push has come to the pushed pose, and when (s) it last got closer. */
    private double bestIn = Double.POSITIVE_INFINITY;
    private double progressSec;
    private Phase phase = Phase.PUSH_IN;
    private double phaseStartSec;
    private int cyclesDone;
    private boolean failed;

    /**
     * @param press    the FLOWER wiggle being run
     * @param startSec clock time in s when the robot stands at the start pose
     */
    public FlowerWiggleSequence(FlowerPress press, double startSec) {
        this.press = press;
        this.toleranceIn = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
        this.touchIn = press.touchBeforePushedIn();
        this.phaseStartSec = startSec;
        this.progressSec = startSec;
    }

    /** The phase the sequence is in. */
    public Phase phase() {
        return phase;
    }

    /** How many full push-and-release cycles are done. */
    public int cyclesDone() {
        return cyclesDone;
    }

    /** POLLEN knocked out of the FLOWER so far (never more than asked for). They fall on the field: the robot holds none of them. */
    public int pollenReleased() {
        return Math.min(FlowerWiggle.pollenFor(press.spec, cyclesDone), press.count);
    }

    /**
     * Safety: true if a push never reached its pose, nor the ball, within {@code Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC} (robot blocked?),
     * or a slide back never got back: fail closed. The robot slides back, retreats and skips the rest of this wiggle.
     */
    public boolean failed() {
        return failed;
    }

    /** True once the robot is to retreat (finished or gave up). */
    public boolean finished() {
        return phase == Phase.RETREAT;
    }

    /**
     * Advances the sequence and says what to do. Call it every loop.
     *
     * @param nowSec clock in s (any origin, must run forward)
     * @param pose   robot pose (in, rad)
     */
    public Command update(double nowSec, Pose2 pose) {
        double waited = nowSec - phaseStartSec;
        switch (phase) {
            case PUSH_IN: {
                double left = Math.abs(sidewaysErrorIn(pose, press.pushed));
                if (left < bestIn - PROGRESS_IN) {
                    bestIn = left;
                    progressSec = nowSec;
                }
                if (left <= toleranceIn) {
                    enter(Phase.HOLD_PUSH, nowSec);
                } else if (left <= touchIn && nowSec - progressSec >= STALL_SEC) {
                    // The wheel is on the ball but the ball did not give: it was pressed, so slide back and go on with the next cycle.
                    enter(Phase.PUSH_BACK, nowSec);
                } else if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC) {
                    failed = true;
                    enter(Phase.PUSH_BACK, nowSec);
                }
                break;
            }
            case HOLD_PUSH:
                if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC) {
                    enter(Phase.PUSH_BACK, nowSec);
                }
                break;
            case PUSH_BACK:
                if (arrived(pose, press.start)) {
                    if (failed) {
                        enter(Phase.RETREAT, nowSec);
                    } else {
                        cyclesDone++;
                        enter(Phase.HOLD_RELEASE, nowSec);
                    }
                } else if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC) {
                    failed = true;
                    enter(Phase.RETREAT, nowSec);
                }
                break;
            case HOLD_RELEASE:
                if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC) {
                    enter(cyclesDone >= press.cycles ? Phase.RETREAT : Phase.PUSH_IN, nowSec);
                }
                break;
            default:
                break;
        }
        return command();
    }

    private void enter(Phase next, double nowSec) {
        phase = next;
        phaseStartSec = nowSec;
        bestIn = Double.POSITIVE_INFINITY;
        progressSec = nowSec;
    }

    /** True if the robot is within the slide tolerance (in) of the target, sideways. */
    private boolean arrived(Pose2 pose, Pose2 target) {
        return Math.abs(sidewaysErrorIn(pose, target)) <= toleranceIn;
    }

    /**
     * Inches still to go to the robot's LEFT to reach {@code target} (negative = to the right), in the robot's own frame.
     * The slide is sideways, so this is the error that counts. {@code FlowerSlide} uses the same number.
     */
    public static double sidewaysErrorIn(Pose2 pose, Pose2 target) {
        double dx = target.x - pose.x;
        double dy = target.y - pose.y;
        return -dx * Math.sin(pose.heading) + dy * Math.cos(pose.heading);
    }

    /** The command for the current phase. The intake runs during the wiggle (robot test 2026-12-04: it spins the POLLEN outward), off after a give-up. */
    public Command command() {
        boolean intake = phase != Phase.RETREAT && !failed;
        switch (phase) {
            case PUSH_IN:
            case HOLD_PUSH:
                return new Command(press.pushed, intake, phase);
            case RETREAT:
                return new Command(press.retreat, false, phase);
            default:
                return new Command(press.start, intake, phase);
        }
    }
}
