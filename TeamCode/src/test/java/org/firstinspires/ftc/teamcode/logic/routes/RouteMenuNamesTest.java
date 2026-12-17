package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.HashSet;
import java.util.Set;

import org.junit.Test;

/** Every route has a short, unique Driver Station menu name. */
public class RouteMenuNamesTest {

    /** One action word of a menu name. */
    private static final String ACTION = "(WAIT|SHOOT \\d+|SIDE FLOWER|FLOWER|GARDEN|PICK UP|PARK)";

    /**
     * Situation: every catalog route. Expected: its menu name is made from its steps, not its title: an optional team name, then
     * only action words, ending in PARK (every route parks). Short and not empty.
     */
    @Test
    public void everyRouteHasAShortName() {
        java.util.regex.Pattern made = java.util.regex.Pattern.compile("([^:,]+: )?" + ACTION + "(, " + ACTION + ")*");
        for (AutoRoute r : RouteCatalog.all()) {
            String name = RouteMenuNames.of(r);
            assertFalse(r.id() + ": the menu shows the title, not a name made from the steps", name.equals(r.title()));
            assertTrue(r.id() + ": \"" + name + "\" is not a list of action words", made.matcher(name).matches());
            assertTrue(r.id() + ": \"" + name + "\" does not end in PARK", name.endsWith("PARK"));
            assertTrue(r.id() + ": \"" + name + "\" is longer than " + RouteMenuNames.MAX_LENGTH,
                    name.length() <= RouteMenuNames.MAX_LENGTH);
            assertFalse(r.id() + ": no empty name", name.trim().isEmpty());
        }
    }

    @Test
    public void namesAreUniqueSoDriversCanTellRoutesApart() {
        Set<String> seen = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("two routes are both called \"" + RouteMenuNames.of(r) + "\"", seen.add(RouteMenuNames.of(r)));
        }
    }

    /**
     * Situation (bug from the review): BLUE turns a RED route half a turn, so a fixed wall in the name ("rear wall") is the audience
     * wall on BLUE and contradicts the Start line under it. Expected: no name uses a fixed field wall or alliance word.
     */
    @Test
    public void noNameUsesAWallThatChangesWithTheAlliance() {
        java.util.regex.Pattern fixed = java.util.regex.Pattern.compile("(?i)\\b(audience|rear|red|blue)\\b");
        for (AutoRoute r : RouteCatalog.all()) {
            String name = RouteMenuNames.of(r);
            assertFalse(r.id() + ": \"" + name + "\" names a wall that changes with the alliance", fixed.matcher(name).find());
        }
    }

    /** Situation: BLUE turns tile A1 into F6. Expected: no name holds a tile name; the menu shows the start tile on its own line. */
    @Test
    public void noNameUsesATileName() {
        java.util.regex.Pattern tile = java.util.regex.Pattern.compile("\\b[A-F][1-6]\\b");
        for (AutoRoute r : RouteCatalog.all()) {
            String name = RouteMenuNames.of(r);
            assertFalse(r.id() + ": \"" + name + "\" names a tile", tile.matcher(name).find());
        }
    }

    @Test
    public void theNameIsTheSameForBothAlliances() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (org.firstinspires.ftc.teamcode.logic.field.Alliance a : org.firstinspires.ftc.teamcode.logic.field.Alliance.values()) {
                assertTrue(r.id(), RouteMenuNames.of(r).equals(RouteMenuNames.of(r.forAlliance(a))));
            }
        }
    }

    /** Situation: the user asked for "M^2: WAIT, SHOOT, FLOWER, PARK". Expected: the action words after the colon are UPPERCASE. */
    @Test
    public void theActionWordsAreUppercase() {
        for (AutoRoute r : RouteCatalog.all()) {
            String name = RouteMenuNames.of(r);
            String actions = name.substring(name.indexOf(':') + 1);
            assertTrue(r.id() + ": \"" + name + "\" has lowercase action words", actions.equals(actions.toUpperCase(java.util.Locale.ROOT)));
        }
    }
}
