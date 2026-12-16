package org.firstinspires.ftc.teamcode.logic.routes;

/** How a DRIVE leg brakes at its end ({@link LegMotion}). */
public enum LegStop {
    /** Gently only if it backs while the robot holds POLLEN (so they stay at the intake side). */
    AUTO,
    /** Always gently (M^2's creep to its hold), so the robot stops on the spot. */
    GENTLE,
    /** Never gently, even with POLLEN: the robot must get out of a partner's way in time. */
    QUICK
}
