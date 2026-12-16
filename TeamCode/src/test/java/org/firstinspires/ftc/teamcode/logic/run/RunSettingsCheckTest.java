package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;

/** Tests {@code RunSettingsCheck}: the shipped {@code AutoPlanning.Run} numbers pass and each kind of bad number is caught by name. */
public class RunSettingsCheckTest {

    @Test
    public void theShippedRunSettingsHaveNoErrorAndNoWarning() {
        ConstantsCheck.Report r = RunSettingsCheck.run();
        assertTrue("errors: " + r.errors, r.ok());
        assertTrue("warnings: " + r.warnings, r.warnings.isEmpty());
    }

    @Test
    public void thePickerButtonsAreTheFourDpadDirectionsAsTheStudentsAreTold() {
        assertEquals(Button.DPAD_UP, Controls.MENU_PREVIOUS_ROUTE_BUTTON);
        assertEquals(Button.DPAD_DOWN, Controls.MENU_NEXT_ROUTE_BUTTON);
        assertEquals(Button.DPAD_LEFT, Controls.ALLIANCE_RED_BUTTON);
        assertEquals(Button.DPAD_RIGHT, Controls.ALLIANCE_BLUE_BUTTON);
        assertEquals(Button.LEFT_BUMPER, Controls.MENU_PREVIOUS_SET_BUTTON);
        assertEquals(Button.RIGHT_BUMPER, Controls.MENU_NEXT_SET_BUTTON);
        assertEquals(Button.X, Controls.MENU_PARK_SIDE_BUTTON);
    }

    @Test
    public void twoMenuFunctionsOnOneButtonIsAnError() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        RunSettingsCheck.checkMenuButtons(r, Button.DPAD_UP, Button.DPAD_UP, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.X);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("MENU_PREVIOUS_ROUTE_BUTTON") && r.errors.get(0).contains("MENU_NEXT_ROUTE_BUTTON"));
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkMenuButtons(ok, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.X);
        assertTrue(ok.errors.isEmpty());
    }

    /** Situation: a set button on Menu, the Menu + A pairing button. Expected: LB/RB pass quietly; Menu is one warning, never an error. */
    @Test
    public void aMenuButtonOnMenuOrAIsOnlyAWarning() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkMenuButtons(ok, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.X);
        assertTrue(ok.errors.isEmpty() && ok.warnings.isEmpty());
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        RunSettingsCheck.checkMenuButtons(r, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.START, Button.X);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
        assertEquals(r.warnings.toString(), 1, r.warnings.size());
        assertEquals("Controls.MENU_NEXT_SET_BUTTON is Menu (Start): Menu + A assigns gamepad 1 and would also press it.", r.warnings.get(0));
    }

    /** Situation: a set button is also a route, alliance or the other set button. Expected: one error naming both settings. */
    @Test
    public void aSetButtonOnAnotherMenuButtonIsAnError() {
        Button[][] clashes = {
                {Button.DPAD_UP, Button.RIGHT_BUMPER},       // previous set = previous route
                {Button.LEFT_BUMPER, Button.DPAD_RIGHT},     // next set = BLUE
                {Button.LEFT_BUMPER, Button.LEFT_BUMPER}};   // both set buttons the same
        String[][] named = {
                {"MENU_PREVIOUS_ROUTE_BUTTON", "MENU_PREVIOUS_SET_BUTTON"},
                {"ALLIANCE_BLUE_BUTTON", "MENU_NEXT_SET_BUTTON"},
                {"MENU_PREVIOUS_SET_BUTTON", "MENU_NEXT_SET_BUTTON"}};
        for (int k = 0; k < clashes.length; k++) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkMenuButtons(r, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                    clashes[k][0], clashes[k][1], Button.X);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains(named[k][0]) && r.errors.get(0).contains(named[k][1]));
        }
    }

    /** Situation: the park side button is also a route, alliance or set button. Expected: one error naming both settings. */
    @Test
    public void theParkSideButtonOnAnotherMenuButtonIsAnError() {
        Button[] clashes = {Button.DPAD_UP, Button.DPAD_RIGHT, Button.RIGHT_BUMPER};
        String[] named = {"MENU_PREVIOUS_ROUTE_BUTTON", "ALLIANCE_BLUE_BUTTON", "MENU_NEXT_SET_BUTTON"};
        for (int k = 0; k < clashes.length; k++) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkMenuButtons(r, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                    Button.LEFT_BUMPER, Button.RIGHT_BUMPER, clashes[k]);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains(named[k]) && r.errors.get(0).contains("MENU_PARK_SIDE_BUTTON"));
        }
        ConstantsCheck.Report a = new ConstantsCheck.Report();
        RunSettingsCheck.checkMenuButtons(a, Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.A);
        assertTrue(a.errors.toString(), a.errors.isEmpty());
        assertEquals("A pairs gamepad 1: only a warning", 1, a.warnings.size());
    }

    @Test
    public void badMoveToleranceAndTimeoutNumbersAreErrors() {
        // arguments: pos tol, loose in, speed, loose still s, turn done deg, pre-turn min deg, turn timeout s, timeout speed
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkMoves(ok, 1.5, 4.0, 6.0, 0.6, 4.0, 5.0, 2.5, 25.0);
        assertTrue(ok.errors.toString(), ok.errors.isEmpty());

        ConstantsCheck.Report zero = new ConstantsCheck.Report();
        RunSettingsCheck.checkMoves(zero, 0.0, 4.0, 6.0, 0.6, 4.0, 5.0, 2.5, 25.0);
        assertTrue(zero.errors.toString(), zero.errors.size() == 1 && zero.errors.get(0).contains("ARRIVE_POS_TOL_IN"));

        ConstantsCheck.Report loose = new ConstantsCheck.Report();
        RunSettingsCheck.checkMoves(loose, 3.0, 2.0, 6.0, 0.6, 4.0, 5.0, 2.5, 25.0);
        assertTrue(loose.errors.toString(), loose.errors.size() == 1 && loose.errors.get(0).contains("ARRIVE_LOOSE_IN"));

        ConstantsCheck.Report turn = new ConstantsCheck.Report();
        RunSettingsCheck.checkMoves(turn, 1.5, 4.0, 6.0, 0.6, 5.0, 5.0, 2.5, 25.0);
        assertTrue("a finished turn must not be big enough to start another: " + turn.errors, turn.errors.size() == 1 && turn.errors.get(0).contains("PRE_TURN_MIN_DEG"));

        ConstantsCheck.Report timeout = new ConstantsCheck.Report();
        RunSettingsCheck.checkMoves(timeout, 1.5, 4.0, 6.0, 0.6, 4.0, 5.0, 0.0, 25.0);
        assertTrue(timeout.errors.toString(), timeout.errors.size() == 1 && timeout.errors.get(0).contains("TURN_TIMEOUT_SEC"));
    }

    @Test
    public void aNonPositiveFlowerToleranceIsAnError() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkFlowerTolerances(ok, 1.0);
        assertTrue(ok.errors.isEmpty() && ok.warnings.isEmpty());
        for (double bad : new double[] {0.0, -1.0}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkFlowerTolerances(r, bad);
            assertEquals(r.errors.toString(), 1, r.errors.size());
        }
    }

    @Test
    public void aShootStepTimeoutShorterThanTheLongestVolleyIsAWarning() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        RunSettingsCheck.checkShootStep(r, 6.0, 5.0, 3.5);
        assertTrue(r.errors.isEmpty());
        assertEquals(r.warnings.toString(), 1, r.warnings.size());
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkShootStep(ok, 12.0, 5.0, 3.5);
        assertTrue(ok.warnings.isEmpty() && ok.errors.isEmpty());
        ConstantsCheck.Report bad = new ConstantsCheck.Report();
        RunSettingsCheck.checkShootStep(bad, 0.0, 5.0, 3.5);
        assertEquals(1, bad.errors.size());
    }

    @Test
    public void odometryAndCameraCheckValuesThatCouldNeverPassOrTripAreErrors() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        RunSettingsCheck.checkOdometry(ok, 3.0, 5.0, 0.5, 5, 1.0);
        assertTrue(ok.errors.toString(), ok.errors.isEmpty());
        RunSettingsCheck.checkOdometry(ok, 6.0, 15.0, 0.5, 10, 1.0);
        assertTrue("the caps themselves pass: " + ok.errors, ok.errors.isEmpty());
        ConstantsCheck.Report shipped = RunSettingsCheck.run();
        assertTrue(shipped.errors.toString(), shipped.errors.isEmpty());
        double[][] bad = {{0.0, 5.0, 0.5, 5, 1.0}, {3.0, 0.0, 0.5, 5, 1.0}, {3.0, 5.0, 0.0, 5, 1.0}, {3.0, 5.0, 0.5, 0, 1.0}, {3.0, 5.0, 0.5, 5, -1.0},
                // above the fixed caps: 6 in, 15 deg, 10 loops
                {6.01, 5.0, 0.5, 5, 1.0}, {3.0, 15.01, 0.5, 5, 1.0}, {3.0, 5.0, 0.5, 11, 1.0}};
        for (double[] b : bad) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkOdometry(r, b[0], b[1], b[2], (int) b[3], b[4]);
            assertEquals(r.errors.toString(), 1, r.errors.size());
        }
    }
}
