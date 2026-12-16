package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Which end of the own LOADING ZONE the robot parks at, LEFT or RIGHT as the drive team sees it. The drive team stands behind its
 * alliance wall and looks across the field (RED: the red wall, looking +x; BLUE: the blue wall, looking -x). BLUE is RED turned half a
 * turn, so the same words fit both alliances: RIGHT is the zone end nearer the HIVE, LEFT the corner end (RED frame: low y / high y).
 */
public enum ParkSide {
    /** The corner end of the zone (RED frame: the rear end, high y), on the drive team's left. */
    LEFT("LEFT", "corner end"),
    /** The HIVE end of the zone (RED frame: the audience end, low y), on the drive team's right. */
    RIGHT("RIGHT", "HIVE end");

    /** "LEFT" or "RIGHT", for the Driver Station. */
    public final String label;
    /** "corner end" or "HIVE end": which end of the LOADING ZONE that is. */
    public final String zoneEnd;

    ParkSide(String label, String zoneEnd) {
        this.label = label;
        this.zoneEnd = zoneEnd;
    }

    /** The other side. */
    public ParkSide other() {
        return this == LEFT ? RIGHT : LEFT;
    }

    /** "RIGHT (HIVE end)": the side and its zone end, short. */
    public String text() {
        return label + " (" + zoneEnd + ")";
    }

    /** The side a park pose (RED frame) is on: below the zone's middle (in y) is the HIVE end (RIGHT), else the corner end (LEFT). */
    public static ParkSide of(Pose2 redPark) {
        double middle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
        return redPark.y < middle ? RIGHT : LEFT;
    }

    /** The side a route parks on (its last PARK step, RED frame); null if it has no PARK step. */
    public static ParkSide of(AutoRoute route) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        Step.Park park = null;
        for (Step s : red.steps()) {
            if (s instanceof Step.Park) {
                park = (Step.Park) s;
            }
        }
        return park == null ? null : of(park.pose());
    }
}
