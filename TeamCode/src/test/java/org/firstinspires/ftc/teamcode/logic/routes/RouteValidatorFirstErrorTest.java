package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.junit.Test;

/**
 * Tests {@link RouteValidator#firstError}, the quick check the start search uses: it returns null exactly when
 * {@link RouteValidator#validate} finds no ERROR, and its error is one the full check also lists.
 */
public class RouteValidatorFirstErrorTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private static void assertAgrees(AutoRoute route) {
        RouteValidator validator = new RouteValidator();
        List<Issue> full = validator.validate(route);
        Issue first = validator.firstError(route);
        assertEquals(route.id() + " " + route.alliance() + ": " + full, RouteValidator.isRunnable(full), first == null);
        if (first != null) {
            boolean listed = false;
            for (Issue i : full) {
                listed |= i.isError() && i.rule == first.rule && i.stepIndex == first.stepIndex && i.message.equals(first.message);
            }
            assertTrue(route.id() + ": the first error is not among the full findings: " + first + "\n" + full, listed);
        }
    }

    /** Situation: every catalog route, both alliances, also from moved starts. Expected: it agrees with the full check. */
    @Test
    public void itSaysTheSameAsTheFullCheckForTheCatalogAndForMovedStarts() {
        for (AutoRoute route : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute own = route.forAlliance(a);
                assertAgrees(own);
                AllianceField field = new AllianceField(new FieldModel(), a);
                for (StartRobustness.Move m : StartRobustness.moves(field, own.startPose())) {
                    assertAgrees(own.withStartPose(m.start));
                }
            }
        }
    }

    /**
     * Situation: bad routes (start through the wall, leg through the HIVE, volley with nothing to fire, too long) and a legal route.
     * Expected: {@code firstError} finds an ERROR that the full check lists for each bad route, and null for the legal one.
     */
    @Test
    public void itFindsAnErrorOfEveryKindAndNullForALegalRoute() {
        RouteValidator validator = new RouteValidator();
        AutoRoute legal = RouteAnalysisTest.corridorPark().build();
        assertNull(validator.firstError(legal));
        AutoRoute[] bad = {
                AutoRoute.builder("wall").start(35.0, 8.0, -90).waitSeconds(1).build(),
                AutoRoute.builder("hive").start(58.0, FRONT, -90).driveConstant(58.0, 120.0, -90).build(),
                AutoRoute.builder("empty").start(58.0, FRONT, -90).shootUp(4).shootUp(4).build(),
                AutoRoute.builder("long").start(58.0, FRONT, -90).waitSeconds(40.0).build(),
                AutoRoute.builder("side").start(58.0, FRONT, -90).driveConstant(90.0, FRONT, -90).build(),
        };
        for (AutoRoute r : bad) {
            Issue i = validator.firstError(r);
            assertNotNull(r.id() + " should have an ERROR: " + validator.validate(r), i);
            assertTrue(i.isError());
            assertAgrees(r);
        }
    }
}
