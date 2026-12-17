package org.firstinspires.ftc.teamcode.logic.light;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * What the indicator light shows: a color, solid or flashing. {@link #teleOp} and {@link #auto} pick it from the robot's state
 * (first match wins, most important first). {@link #positionAt} turns it into the servo position for this moment.
 */
public final class LightPattern {
    /** How the color is shown. */
    public enum Flash { SOLID, SLOW, FAST }

    public final LightColor color;
    public final Flash flash;
    /** Short words for the Driver Station ("green, fast flash: shooting"). */
    public final String meaning;

    public LightPattern(LightColor color, Flash flash, String meaning) {
        this.color = color;
        this.flash = flash;
        this.meaning = meaning;
    }

    /** The robot's state in TELEOP, as the light needs it. */
    public static final class TeleOpState {
        /** s since PLAY. */
        public double nowSec;
        /** True when the robot knows where it is on the field (camera or start pose). */
        public boolean fieldKnown;
        /** Auto-score state (null = no drive, no auto-score). */
        public AutoShootController.State shoot;
        public FlowerAssist.State flower;
        public ParkAssist.State park;
    }

    /**
     * The TELEOP light. Order (the booklet's light table uses the same order): fault, end-game start (its first seconds),
     * shooting, aiming, FLOWER, park, end game, position unknown, ready. No alliance color after PLAY: red and blue only mean
     * something before PLAY.
     */
    public static LightPattern teleOp(TeleOpState s) {
        if (s.shoot == AutoShootController.State.FAULT || s.park == ParkAssist.State.FAULT) {
            return new LightPattern(LightColor.RED, Flash.FAST, "red, fast flash: an assist gave up (let go of the button)");
        }
        // The end game starts: white over everything but a fault for a few seconds, so the drivers always see it.
        double intoEndGame = s.nowSec - BioBuzzConstants.Light.END_GAME_FROM_SEC;
        if (intoEndGame >= 0.0 && intoEndGame < BioBuzzConstants.Light.END_GAME_ALERT_SEC) {
            return endGame();
        }
        if (s.shoot == AutoShootController.State.FEED) {
            return new LightPattern(LightColor.GREEN, Flash.FAST, "green, fast flash: shooting");
        }
        if (s.shoot == AutoShootController.State.PLAN || s.shoot == AutoShootController.State.APPROACH
                || s.shoot == AutoShootController.State.ALIGN) {
            // green like shooting (same RT press), slow flash; yellow is only AUTO's tip wait, so it never meets orange
            return new LightPattern(LightColor.GREEN, Flash.SLOW, "green, slow flash: aiming and spinning up");
        }
        if (s.flower != null && FlowerAssist.collecting(s.flower)) {
            return new LightPattern(LightColor.VIOLET, Flash.SOLID, "violet: FLOWER collect");
        }
        if (s.flower == FlowerAssist.State.HAND) {
            return new LightPattern(LightColor.VIOLET, Flash.SLOW, "violet, flashing: FLOWER by hand (shovel out, intake on, you drive)");
        }
        if (s.park == ParkAssist.State.PARKED) {
            return new LightPattern(LightColor.AZURE, Flash.SOLID, "azure: parked");
        }
        if (s.park == ParkAssist.State.PLAN || s.park == ParkAssist.State.DRIVING) {
            return new LightPattern(LightColor.AZURE, Flash.SLOW, "azure, flashing: driving to park");
        }
        if (intoEndGame >= 0.0) {
            return endGame();
        }
        if (!s.fieldKnown) {
            return new LightPattern(LightColor.ORANGE, Flash.SOLID, "orange: field position not known (assists refuse)");
        }
        return new LightPattern(LightColor.WHITE, Flash.SOLID, "white: ready, nothing running");
    }

    private static LightPattern endGame() {
        return new LightPattern(LightColor.WHITE, Flash.SLOW, "white, flashing: end game, go park");
    }

    /** The TELEOP light after a loop error (sticks only): red, fast flash. */
    public static LightPattern loopError() {
        return new LightPattern(LightColor.RED, Flash.FAST, "red, fast flash: loop error, sticks only");
    }

    /** The light before PLAY in TELEOP (and AUTO): the alliance color, or orange while the position is not known. */
    public static LightPattern init(Alliance alliance, boolean ok) {
        return ok ? allianceColor(alliance, "ready") : new LightPattern(LightColor.ORANGE, Flash.FAST, "orange, fast flash: not ready (see the Driver Station)");
    }

    /** The AUTO light from the route runner's phase (null = not started). */
    public static LightPattern auto(Alliance alliance, RouteExecutor.Phase phase) {
        if (phase == null) {
            return allianceColor(alliance, "waiting");
        }
        switch (phase) {
            case STOPPED:
                return new LightPattern(LightColor.RED, Flash.FAST, "red, fast flash: the route stopped");
            case FINISHED:
                return new LightPattern(LightColor.WHITE, Flash.SOLID, "white: route done");
            case SHOOTING:
                return new LightPattern(LightColor.GREEN, Flash.FAST, "green, fast flash: shooting");
            case WAITING_FOR_TIP:
            case CONFIRMING_TIP:
                return new LightPattern(LightColor.YELLOW, Flash.SLOW, "yellow, flashing: waiting for the tip");
            case INTAKE_LINE_UP:
            case INTAKE_APPROACH:
            case INTAKE_WIGGLE:
            case INTAKING:
            case INTAKE_RETREAT:
                return new LightPattern(LightColor.VIOLET, Flash.SOLID, "violet: taking GARDEN POLLEN");
            case FLOWER_LINE_UP:
            case FLOWER_EXTEND:
            case FLOWER_DRIVE_IN:
            case FLOWER_COLLECT:
            case FLOWER_BACK_OUT:
                return new LightPattern(LightColor.VIOLET, Flash.SOLID, "violet: FLOWER collect");
            case PARKING:
                return new LightPattern(LightColor.AZURE, Flash.SLOW, "azure, flashing: parking");
            default:
                return new LightPattern(LightColor.WHITE, Flash.SOLID, "white: driving the route");
        }
    }

    private static LightPattern allianceColor(Alliance alliance, String what) {
        return alliance == Alliance.BLUE ? new LightPattern(LightColor.BLUE, Flash.SOLID, "blue: " + what)
                : new LightPattern(LightColor.RED, Flash.SOLID, "red: " + what);
    }

    /** The servo position now: the color, or off in the dark half of each flash. Off when the light is disabled. */
    public double positionAt(double nowSec) {
        if (!BioBuzzConstants.Light.ENABLED) {
            return LightColor.OFF.position;
        }
        if (flash == Flash.SOLID) {
            return color.position;
        }
        double hz = flash == Flash.FAST ? BioBuzzConstants.Light.FAST_FLASH_HZ : BioBuzzConstants.Light.SLOW_FLASH_HZ;
        double phase = nowSec * hz - Math.floor(nowSec * hz);   // 0-1 inside one flash
        return phase < HALF ? color.position : LightColor.OFF.position;
    }

    /** First half of each flash on, second half off. */
    private static final double HALF = 0.5;
}
