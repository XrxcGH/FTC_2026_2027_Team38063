package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.function.DoubleSupplier;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Button rules for the shooter and intake, shared by both TeleOps. Call {@link #update} every loop; either gamepad can press.
 * The shoot button (each TeleOp passes its own; let go = flywheel brakes), right bumper = intake; jam clearing beats both. Feeder waits for MANUAL_MIN_TPS.
 * Each TeleOp reads its own shovel button and passes "the shovel is out" in: the intake then runs as if the intake button were held.
 * The gate arm: with a speed reading it opens early once the robot stands still (it closes again if the robot moves before the first
 * POLLEN); with none (Manual TeleOp) once the flywheel is fast enough. The feeder waits until it is fully open; letting go closes it.
 */
final class ManualMechanisms {
    private final Launcher launcher;
    private final Intake intake;
    // The gate arm between feeder and flywheel, and the clock it uses (s).
    private final BallGate gate;
    private final DoubleSupplier clockSec;

    // What the last update() decided, for the Driver Station screen.
    private boolean shooting;
    private boolean feeding;
    /** True while the shovel collects a FLOWER (set by {@link #update}): the feeder creeps forward while the intake pulls in. */
    private boolean flowerCreep;
    private boolean intaking;
    private boolean reversingRoller;
    private boolean unjammingIndexer;
    private boolean unjammingShooter;
    // Flywheel speed (ticks/s) read once in the last update(); the screen reuses it.
    private double flywheelTps;
    // Flywheel speed (ticks/s) while nothing is asked for: BioBuzzRobot's pre-spin; 0 = the flywheel brakes.
    private double idleTps;

    ManualMechanisms(Launcher launcher, Intake intake) {
        this(launcher, intake, new BallGate(), () -> System.nanoTime() / 1e9);
    }

    /** For tests: a gate with its own opening time and a pretend clock (s). */
    ManualMechanisms(Launcher launcher, Intake intake, BallGate gate, DoubleSupplier clockSec) {
        this.gate = gate;
        this.clockSec = clockSec;
        this.launcher = launcher;
        this.intake = intake;
    }

    /**
     * Reads the buttons and drives the mechanisms. Call once per loop.
     *
     * @param operator gamepad 2 (not connected = presses nothing)
     * @param shootTps flywheel shooting speed, in ticks/s
     * @param shovelIntake true while the shovel is out to collect (the OpMode's own button or assist): the intake pulls in
     * @param shootButton the button that shoots (either gamepad)
     */
    void update(Gamepad driver, Gamepad operator, double shootTps, boolean shovelIntake, Button shootButton) {
        update(driver, operator, shootTps, Double.NaN, Double.NaN, false, shovelIntake, shootButton);
    }

    /**
     * As above, with the robot's motion for the gate: {@code speedInPerSec} (in/s) and {@code turnDegPerSec} (deg/s) measured now
     * (NaN = no odometry: the gate opens only at speed), {@code driveCommanded} = the sticks or an assist drive the robot.
     */
    void update(Gamepad driver, Gamepad operator, double shootTps, double speedInPerSec, double turnDegPerSec, boolean driveCommanded,
                boolean shovelIntake, Button shootButton) {
        boolean shootAsked = held(driver, operator, shootButton);
        // Intake is a button (the right bumper) so the left hand can drive slowly (left stick + left bumper) at the same time.
        // A shovel out to collect runs the intake too (jam, reverse and shoot still win, as for the button).
        boolean intakeAsked = held(driver, operator, Controls.INTAKE_BUTTON) || shovelIntake;
        flowerCreep = shovelIntake;
        // Priority rules (jam beats shoot beats intake) are in ManualRules, where they are unit-tested.
        ManualRules.Decision d = ManualRules.decide(shootAsked, intakeAsked,
                held(driver, operator, Controls.UNJAM_INDEXER_BUTTON),
                held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON),
                held(driver, operator, Controls.REVERSE_INTAKE_BUTTON));
        apply(d, shootTps, speedInPerSec, turnDegPerSec, driveCommanded);
    }

    /** Carries out one decision with no speed reading (the gate opens only at speed). Package-private for tests. */
    void apply(ManualRules.Decision d, double shootTps) {
        apply(d, shootTps, Double.NaN, Double.NaN, false);
    }

    /**
     * Carries out one decision on the flywheel, feeder, gate and roller. Motion as in {@link #update}: speed (in/s),
     * turn rate (deg/s), NaN = unknown; {@code driveCommanded} = told to move. Package-private for tests.
     */
    void apply(ManualRules.Decision d, double shootTps, double speedInPerSec, double turnDegPerSec, boolean driveCommanded) {
        shooting = d.shoot;
        intaking = d.pullingIn();
        reversingRoller = d.rollerDirection < 0;
        unjammingIndexer = d.reverseIndexer;
        unjammingShooter = d.reverseShooter;
        feeding = false;
        flywheelTps = launcher.velocity();
        double now = clockSec.getAsDouble();

        if (d.reverseShooter) {
            // Flywheel slowly backward (the launcher forgets any forward speed first).
            launcher.setTargetVelocity(0.0);
            launcher.reverseFlywheel(true);
            if (d.reverseIndexer) {
                launcher.feederReverse();
            } else {
                launcher.feederStop();
            }
        } else {
            launcher.reverseFlywheel(false);
            if (d.reverseIndexer) {
                launcher.setTargetVelocity(0.0);
                launcher.feederReverse();
            } else if (d.shoot) {
                // Spin up. The gate opens early while the robot stands still (no speed reading: once fast enough). The feeder runs
                // only once the gate is fully open and the flywheel is fast enough; after that the gate stays open until let go.
                launcher.setTargetVelocity(shootTps);
                boolean fastEnough = flywheelTps > feedAboveTps(shootTps);
                gate.update(now, true, fastEnough, speedInPerSec, turnDegPerSec, driveCommanded);
                feeding = fastEnough && gate.fullyOpen();
                if (feeding) {
                    gate.feederRan();
                }
                launcher.setGateOpen(gate.commandedOpen());
                launcher.setFeederOn(feeding);
            } else {
                // Nothing asked for: the flywheel brakes to a stop (or keeps the pre-spin speed) and the feeder stops.
                launcher.setTargetVelocity(idleTps);
                // a shovel collecting a FLOWER: the feeder creeps forward (gate closed) so POLLEN do not stick on it
                launcher.setFeeder(false, flowerCreep && d.rollerDirection > 0);
            }
        }

        if (!d.shoot || d.reverseShooter || d.reverseIndexer) {
            // Not shooting: close the gate (the launcher still opens it while a jam is cleared).
            gate.update(now, false, false);
            launcher.setGateOpen(false);
        }

        // Intake roller: pull in, push out, or off.
        if (d.rollerDirection > 0) {
            intake.startIntake();
        } else if (d.rollerDirection < 0) {
            intake.reverseIntake(BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER);
        } else {
            intake.stopIntake();
        }
    }

    /**
     * BioBuzzRobot's pre-spin: while no button asks for the flywheel, hold it at {@code tps} (ticks/s) with the gate closed and the
     * feeder off; 0 (the default) = it brakes to a stop. Set it before {@link #update}.
     */
    void setIdleSpeed(double tps) {
        idleTps = tps;
    }

    /** Flywheel speed (ticks/s) above which the feeder may run when shooting at {@code shootTps}. */
    static double feedAboveTps(double shootTps) {
        return ManualRules.feedThresholdTps(shootTps, BioBuzzConstants.Shooter.MANUAL_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
    }

    /** True while the gate arm is told to be open for shooting. */
    boolean gateOpen() {
        return gate.commandedOpen();
    }

    /** Stops everything (the flywheel brakes, the gate closes). Call at the end of the OpMode. */
    void stop() {
        gate.close();
        launcher.stop();
        intake.stopIntake();
        clearStatus();
    }

    /**
     * Clears the screen status without touching hardware. Use when something else (auto-shoot) has the mechanisms. The hand shoot gate
     * is reset too (closed, nothing fed), so a later hand shot waits the full still and opening time again.
     */
    void clearStatus() {
        gate.update(clockSec.getAsDouble(), false, false);
        shooting = false;
        feeding = false;
        intaking = false;
        reversingRoller = false;
        unjammingIndexer = false;
        unjammingShooter = false;
    }

    /** True while the shoot trigger is held and nothing with higher priority is active. */
    boolean shooting() {
        return shooting;
    }

    /** True while the feeder is pushing POLLEN into the flywheel. */
    boolean feeding() {
        return feeding;
    }

    /** Flywheel speed from the last update(), in ticks/s. */
    double flywheelTps() {
        return flywheelTps;
    }

    /** True while the intake pulls POLLEN in. */
    boolean intaking() {
        return intaking;
    }

    /** True while the intake roller runs backward. */
    boolean reversingRoller() {
        return reversingRoller;
    }

    /** True while the indexer (feeder) runs slowly backward. */
    boolean unjammingIndexer() {
        return unjammingIndexer;
    }

    /** True while the flywheel runs backward. */
    boolean unjammingShooter() {
        return unjammingShooter;
    }

    /** True if a jam-clearing button is held on either gamepad (BioBuzzRobot uses it to cancel auto-shoot). */
    static boolean jamButtonHeld(Gamepad driver, Gamepad operator) {
        return held(driver, operator, Controls.UNJAM_INDEXER_BUTTON)
                || held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON);
    }

    /** True if {@code b} is held on the driver's gamepad or the operator's (null = not connected). */
    static boolean held(Gamepad driver, Gamepad operator, Button b) {
        return GamepadButtons.pressed(driver, b) || (operator != null && GamepadButtons.pressed(operator, b));
    }
}
