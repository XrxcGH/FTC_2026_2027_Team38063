package org.firstinspires.ftc.teamcode.logic.light;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/** Tests {@link LightPattern}: which color and flash each robot state shows, and the flashing itself. */
public class LightPatternTest {
    private static final double EPS = 1e-9;

    @After
    public void restore() {
        BioBuzzConstants.Light.ENABLED = true;
    }

    private static LightPattern.TeleOpState idle() {
        LightPattern.TeleOpState s = new LightPattern.TeleOpState();
        s.nowSec = 10.0;
        s.fieldKnown = true;
        s.shoot = AutoShootController.State.IDLE;
        s.flower = FlowerAssist.State.IDLE;
        s.park = ParkAssist.State.IDLE;
        return s;
    }

    /** Situation: nothing running after PLAY; then INIT on each alliance. Expected: white, solid; the alliance color only in INIT. */
    @Test
    public void idleShowsWhiteAndInitShowsTheAllianceColor() {
        LightPattern p = LightPattern.teleOp(idle());
        assertEquals(LightColor.WHITE, p.color);
        assertEquals(LightPattern.Flash.SOLID, p.flash);
        assertEquals(LightColor.RED, LightPattern.init(Alliance.RED, true).color);
        assertEquals(LightColor.BLUE, LightPattern.init(Alliance.BLUE, true).color);
        assertEquals(LightColor.ORANGE, LightPattern.init(Alliance.BLUE, false).color);
    }

    /** Situation: every state after PLAY (TELEOP and AUTO). Expected: never red solid or blue, so the alliance color means nothing after PLAY. */
    @Test
    public void noAllianceColorAfterPlay() {
        List<LightPattern> all = new ArrayList<>();
        for (AutoShootController.State a : AutoShootController.State.values()) {
            for (FlowerAssist.State f : FlowerAssist.State.values()) {
                for (ParkAssist.State k : ParkAssist.State.values()) {
                    for (double t : new double[]{10.0, BioBuzzConstants.Light.END_GAME_FROM_SEC + 0.1, BioBuzzConstants.Light.END_GAME_FROM_SEC + 10.0}) {
                        for (boolean known : new boolean[]{true, false}) {
                            LightPattern.TeleOpState s = idle();
                            s.shoot = a;
                            s.flower = f;
                            s.park = k;
                            s.nowSec = t;
                            s.fieldKnown = known;
                            all.add(LightPattern.teleOp(s));
                        }
                    }
                }
            }
        }
        for (RouteExecutor.Phase ph : RouteExecutor.Phase.values()) {
            all.add(LightPattern.auto(Alliance.RED, ph));
            all.add(LightPattern.auto(Alliance.BLUE, ph));
        }
        for (LightPattern p : all) {
            assertNotEquals(p.meaning, LightColor.BLUE, p.color);
            assertNotEquals(p.meaning, LightColor.SAGE, p.color);
            assertTrue(p.meaning, p.color != LightColor.RED || p.flash == LightPattern.Flash.FAST);
        }
    }

    /** Situation: each assist state. Expected: its color (aiming green slow, shooting green fast, FLOWER violet); a fault wins over everything. */
    @Test
    public void eachStateHasItsColorAndAFaultWins() {
        LightPattern.TeleOpState s = idle();
        s.shoot = AutoShootController.State.FEED;
        assertEquals(LightColor.GREEN, LightPattern.teleOp(s).color);
        assertEquals(LightPattern.Flash.FAST, LightPattern.teleOp(s).flash);
        s.shoot = AutoShootController.State.ALIGN;
        assertEquals(LightColor.GREEN, LightPattern.teleOp(s).color);
        assertEquals(LightPattern.Flash.SLOW, LightPattern.teleOp(s).flash);
        s.shoot = AutoShootController.State.IDLE;
        for (FlowerAssist.State f : new FlowerAssist.State[]{FlowerAssist.State.LINE_UP, FlowerAssist.State.EXTEND,
                FlowerAssist.State.DRIVE_IN, FlowerAssist.State.COLLECT, FlowerAssist.State.BACK_OUT}) {
            s.flower = f;
            assertEquals(f.toString(), LightColor.VIOLET, LightPattern.teleOp(s).color);
            assertEquals(f.toString(), LightPattern.Flash.SOLID, LightPattern.teleOp(s).flash);
        }
        s.flower = FlowerAssist.State.HAND;
        assertEquals(LightColor.VIOLET, LightPattern.teleOp(s).color);
        assertEquals(LightPattern.Flash.SLOW, LightPattern.teleOp(s).flash);
        s.flower = FlowerAssist.State.IDLE;
        s.park = ParkAssist.State.PARKED;
        assertEquals(LightColor.AZURE, LightPattern.teleOp(s).color);
        s.park = ParkAssist.State.FAULT;
        s.shoot = AutoShootController.State.FEED;
        LightPattern p = LightPattern.teleOp(s);
        assertEquals(LightColor.RED, p.color);
        assertEquals(LightPattern.Flash.FAST, p.flash);
    }

    /** Situation: field position unknown, then the end game. Expected: orange, then white flashing in the last 20 s (known or not). */
    @Test
    public void unknownPositionAndEndGame() {
        LightPattern.TeleOpState s = idle();
        s.fieldKnown = false;
        assertEquals(LightColor.ORANGE, LightPattern.teleOp(s).color);
        s.nowSec = BioBuzzConstants.Light.END_GAME_FROM_SEC;
        assertEquals("the end game shows even with the position unknown", LightColor.WHITE, LightPattern.teleOp(s).color);
        assertEquals(LightColor.RED, LightPattern.loopError().color);
    }

    /** Situation: shooting as the end game starts, then later. Expected: white first (only a fault beats it), then green again. */
    @Test
    public void endGameStartShowsOverEverythingButAFault() {
        LightPattern.TeleOpState s = idle();
        s.shoot = AutoShootController.State.FEED;
        s.nowSec = BioBuzzConstants.Light.END_GAME_FROM_SEC + 0.1;
        assertEquals(LightColor.WHITE, LightPattern.teleOp(s).color);
        s.nowSec = BioBuzzConstants.Light.END_GAME_FROM_SEC - 0.1;
        assertEquals("before the end game", LightColor.GREEN, LightPattern.teleOp(s).color);
        s.nowSec = BioBuzzConstants.Light.END_GAME_FROM_SEC + BioBuzzConstants.Light.END_GAME_ALERT_SEC + 0.1;
        assertEquals("after the alert", LightColor.GREEN, LightPattern.teleOp(s).color);
        s.nowSec = BioBuzzConstants.Light.END_GAME_FROM_SEC + 0.1;
        s.park = ParkAssist.State.FAULT;
        assertEquals("a fault still wins", LightColor.RED, LightPattern.teleOp(s).color);
    }

    /** Situation: the AUTO phases. Expected: shooting green flashing, taking POLLEN and FLOWER violet, driving and done white, stopped red flashing. */
    @Test
    public void autoPhases() {
        assertEquals(LightColor.GREEN, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.SHOOTING).color);
        assertEquals(LightColor.VIOLET, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.FLOWER_COLLECT).color);
        assertEquals(LightColor.VIOLET, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.INTAKING).color);
        assertEquals(LightColor.YELLOW, LightPattern.auto(Alliance.BLUE, RouteExecutor.Phase.WAITING_FOR_TIP).color);
        assertEquals(LightColor.WHITE, LightPattern.auto(Alliance.BLUE, RouteExecutor.Phase.DRIVING).color);
        assertEquals(LightColor.WHITE, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.FINISHED).color);
        assertEquals(LightPattern.Flash.FAST, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.STOPPED).flash);
        assertEquals(LightPattern.Flash.SOLID, LightPattern.auto(Alliance.RED, RouteExecutor.Phase.FINISHED).flash);
    }

    /** Situation: a flashing pattern over one flash; the light disabled. Expected: on, then off; always off when disabled. */
    @Test
    public void flashingTurnsOnAndOff() {
        LightPattern p = new LightPattern(LightColor.GREEN, LightPattern.Flash.FAST, "");
        double period = 1.0 / BioBuzzConstants.Light.FAST_FLASH_HZ;
        assertEquals(BioBuzzConstants.Light.GREEN, p.positionAt(10.0 * period + 0.1 * period), EPS);
        assertEquals(BioBuzzConstants.Light.OFF, p.positionAt(10.0 * period + 0.7 * period), EPS);
        assertEquals(BioBuzzConstants.Light.GREEN, new LightPattern(LightColor.GREEN, LightPattern.Flash.SOLID, "").positionAt(3.3), EPS);
        BioBuzzConstants.Light.ENABLED = false;
        assertEquals(BioBuzzConstants.Light.OFF, p.positionAt(0.0), EPS);
    }
}
