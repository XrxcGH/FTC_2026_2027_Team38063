package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * What the UP cell of our HIVE holds, as whole numbers: its NECTAR and OUR POLLEN fired into it. Partner POLLEN are not counted, so
 * it says "at most this many more". Same rules as the plan ({@link RouteAnalysis}): the cell UP at the start holds the staged NECTAR,
 * a cell that comes up after a tip is empty, and every POLLEN fired counts as in. The tip rule itself is {@link TipModel}.
 */
public final class HiveFill {
    private Side upSide;
    private int nectar;
    private int pollenOurs;
    /** False = we do not know what the UP cell holds (TeleOp without an AUTO hand-off); a tip makes it known (the new cell is empty). */
    private boolean known;

    private HiveFill(Side upSide, int nectar, int pollenOurs, boolean known) {
        this.upSide = upSide;
        this.nectar = nectar;
        this.pollenOurs = pollenOurs;
        this.known = known;
    }

    /** Match start: the {@code up} cell is UP with the staged NECTAR and no POLLEN. */
    public static HiveFill start(Side up) {
        return new HiveFill(up, GameRules.NECTAR_STAGED_IN_UP_CELL, 0, true);
    }

    /** A fill we know (e.g. handed over from AUTO): {@code nectar} NECTAR and {@code pollenOurs} of our POLLEN in the {@code up} cell. */
    public static HiveFill of(Side up, int nectar, int pollenOurs) {
        return new HiveFill(up, Math.max(0, nectar), Math.max(0, pollenOurs), true);
    }

    /** The {@code up} cell is UP but we do not know what it holds (shown as "?"). */
    public static HiveFill unknown(Side up) {
        return new HiveFill(up, 0, 0, false);
    }

    /** We fired {@code n} POLLEN at the {@code target} cell. Only shots at the UP cell count (a DOWN cell cannot hold them). */
    public void fired(Side target, int n) {
        if (target == upSide && n > 0) {
            pollenOurs += n;
        }
    }

    /** The HIVE tipped: {@code newUp} is UP now and empty. Nothing changes if {@code newUp} already is the UP cell. */
    public void flipped(Side newUp) {
        if (newUp == null || newUp == upSide) {
            return;
        }
        upSide = newUp;
        nectar = 0;
        pollenOurs = 0;
        known = true;
    }

    public Side upSide() {
        return upSide;
    }

    /** NECTAR in the UP cell. */
    public int nectar() {
        return nectar;
    }

    /** Our POLLEN in the UP cell. */
    public int pollenOurs() {
        return pollenOurs;
    }

    /** True if we know what the UP cell holds. */
    public boolean known() {
        return known;
    }

    /** True if the count says the cell should have tipped by now (but no tip was seen yet). */
    public boolean full() {
        return known && TipModel.tips(nectar, pollenOurs);
    }

    /** POLLEN still needed to tip the UP cell (0 = it should have tipped); -1 if we do not know. */
    public int stillNeeded() {
        return known ? TipModel.pollenStillNeeded(nectar, pollenOurs) : -1;
    }

    /** What the cell holds in POLLEN-equivalents, e.g. "7 2/3"; "?" if we do not know. */
    public String equivalents() {
        return known ? TipModel.equivalentsText(nectar, pollenOurs) : "?";
    }

    /** Short text for the Driver Hub: "~1 more to tip (ours)", "~0 more: tip not seen (ours)" or "? more to tip (ours)". */
    public String text() {
        if (!known) {
            return "? more to tip (ours)";
        }
        int need = stillNeeded();
        return need > 0 ? "~" + need + " more to tip (ours)" : "~0 more: tip not seen (ours)";
    }

    @Override
    public String toString() {
        return upSide + " cell: " + nectar + " NECTAR + " + pollenOurs + " POLLEN of ours = " + equivalents() + " of "
                + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
    }
}
