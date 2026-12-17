package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The FLOWER routes' laptop and gallery text matches their steps. */
public class FlowerRouteTextTest {

    /** How many FLOWER collects the route plans. */
    private static int flowerCollects(AutoRoute r) {
        int n = 0;
        for (int i = 0; i < r.size(); i++) {
            Step s = r.step(i);
            if (s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.FLOWER) {
                n++;
            }
        }
        return n;
    }

    /**
     * Situation (audit): route 1 collects the rear FLOWER after its rear volley. Expected: its text never tells the partner they
     * may take that FLOWER; it says not to. Without the rear collect it may still offer it.
     */
    @Test
    public void route1DoesNotOfferThePartnerTheRearFlowerItCollects() {
        int withRearCollect = 0;
        for (ParkSide side : ParkSide.values()) {
            AutoRoute r = FlowerRoutes.routes(side).get(0);
            assertTrue(r.id(), FlowerRoutes.FLOWER_COLLECT_PARK.equals(r.id()));
            String text = r.description();
            if (flowerCollects(r) >= 2) {
                withRearCollect++;
                assertFalse(side + ": offers the partner the rear FLOWER it collects", text.contains("a partner may take"));
                assertTrue(side + ": must tell the partner not to take the rear FLOWER", text.contains("NOT to take that FLOWER"));
            } else {
                assertFalse(side + ": says it collects a rear FLOWER it does not", text.contains("which it collects next"));
            }
        }
        assertTrue("route 1 collects the rear FLOWER on at least one park side (the case this test is for)", withRearCollect > 0);
    }
}
