package org.firstinspires.ftc.teamcode.logic.shooting;

/**
 * Manual-control decisions (no FTC SDK; {@code ManualMechanisms} calls it). Priority: clear a jam, then shoot, then pull in.
 * The reverse button pushes POLLEN out at any time. With nothing asked, everything is off and the flywheel brakes.
 */
public final class ManualRules {
    private ManualRules() {
    }

    /** What the mechanisms do this loop. Directions: 1 = pull POLLEN in, -1 = push out, 0 = off. */
    public static final class Decision {
        /** Spin up the flywheel and feed (the feeder still waits for the flywheel speed). */
        public final boolean shoot;
        /** Intake roller at the front. */
        public final int rollerDirection;
        /** Run the feeder (indexer) slowly backward. */
        public final boolean reverseIndexer;
        /** Run the flywheel slowly backward. */
        public final boolean reverseShooter;

        Decision(boolean shoot, int rollerDirection, boolean reverseIndexer, boolean reverseShooter) {
            this.shoot = shoot;
            this.rollerDirection = rollerDirection;
            this.reverseIndexer = reverseIndexer;
            this.reverseShooter = reverseShooter;
        }

        /** True if the intake pulls POLLEN in. */
        public boolean pullingIn() {
            return rollerDirection > 0;
        }

        /** True if the intake pushes POLLEN out. */
        public boolean pushingOut() {
            return rollerDirection < 0;
        }
    }

    /** Decides what to do from the held buttons: a jam button beats shoot, shoot beats intake. */
    public static Decision decide(boolean shootAsked, boolean intakeAsked, boolean indexerJam, boolean shooterJam,
                                  boolean rollerReverseAsked) {
        boolean clearing = indexerJam || shooterJam;
        boolean shoot = shootAsked && !clearing;
        boolean pullIn = intakeAsked && !shoot && !clearing;
        int roller = rollerReverseAsked ? -1 : (pullIn ? 1 : 0);
        return new Decision(shoot, roller, indexerJam, shooterJam);
    }

    /** Flywheel speed (ticks/s) needed before feeding: the same share of {@code shootTps} as {@code minTps} is of {@code normalTps}. */
    public static double feedThresholdTps(double shootTps, double minTps, double normalTps) {
        return shootTps * minTps / normalTps;
    }

    /**
     * New shooting speed (ticks/s) after one press, kept within {@code minTps..maxTps}; {@code direction}: +1 = faster, -1 = slower.
     * A range with min not below max (a bad setting, the INIT screen warns) is ignored: the speed stays as it is.
     */
    public static double trimShootSpeed(double currentTps, int direction, double stepTps, double minTps, double maxTps) {
        if (!(minTps < maxTps)) {
            return currentTps;
        }
        double wanted = currentTps + direction * stepTps;
        return Math.max(minTps, Math.min(maxTps, wanted));
    }

    /**
     * Normal shooting speed (ticks/s): {@code targetTps} kept within {@code minTps..maxTps}.
     * A range with min not below max (a bad setting, the INIT screen warns) is ignored: the target is used as it is.
     */
    public static double normalShootSpeed(double targetTps, double minTps, double maxTps) {
        if (!(minTps < maxTps)) {
            return targetTps;
        }
        return Math.max(minTps, Math.min(maxTps, targetTps));
    }
}
