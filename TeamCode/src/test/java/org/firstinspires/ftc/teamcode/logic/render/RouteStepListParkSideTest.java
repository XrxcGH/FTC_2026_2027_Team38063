package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.junit.Test;

/**
 * Tests that a route page's partner note gives the switch and give-up times of BOTH park sides when the drive team may pick the side
 * (2026-12-16): the times are worked out again for each side and can differ by a few tenths of a second.
 */
public class RouteStepListParkSideTest {

    private static String sec1(double s) {
        return String.format(Locale.ROOT, "%.1f", s);
    }

    /** Situation: route 2 (both park sides offered), RED and BLUE. Expected: each side's note quotes its own times and the other side's. */
    @Test
    public void theNoteQuotesTheOtherParkSidesTimes() {
        AutoRoute right = RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK);
        AutoRoute left = RouteCatalog.withParkSide(right, ParkSide.LEFT);
        assertNotNull(left);
        for (Alliance al : Alliance.values()) {
            RouteAnalysis r = right.forAlliance(al).analyze();
            RouteAnalysis l = left.forAlliance(al).analyze();
            double rSwitch = r.lateAfterSec(r.lateBranchWait());
            double lSwitch = l.lateAfterSec(l.lateBranchWait());
            double rGiveUp = ((Step.WaitForTip) r.lateBranchWait().step).giveUpSec();
            double lGiveUp = ((Step.WaitForTip) l.lateBranchWait().step).giveUpSec();
            assertFalse("the sides differ, so the note must say both", sec1(rGiveUp).equals(sec1(lGiveUp)));
            String rNote = RouteStepList.of(right, al).partnerNote();
            String lNote = RouteStepList.of(left, al).partnerNote();
            assertTrue(rNote, rNote.contains("until " + sec1(rGiveUp) + " s (LEFT park: " + sec1(lGiveUp) + " s;"));
            assertTrue(lNote, lNote.contains("until " + sec1(lGiveUp) + " s (RIGHT park: " + sec1(rGiveUp) + " s;"));
            if (!sec1(rSwitch).equals(sec1(lSwitch))) {
                assertTrue(rNote, rNote.contains(sec1(rSwitch) + " s (LEFT park: " + sec1(lSwitch) + " s)"));
                assertTrue(lNote, lNote.contains(sec1(lSwitch) + " s (RIGHT park: " + sec1(rSwitch) + " s)"));
            }
            String tipBy = sec1(PartnerTeamRoutes.quotedLatestTip(r));
            assertTrue(rNote, rNote.contains("COMPLETE by " + tipBy + " s"));
        }
    }

    /** Situation: a team route (fixed park). Expected: no other side is quoted. */
    @Test
    public void aFixedParkQuotesNoOtherSide() {
        String note = RouteStepList.of(RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS), Alliance.RED).partnerNote();
        assertFalse(note, note.contains(" park: "));
    }
}
