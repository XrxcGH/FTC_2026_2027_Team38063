package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Every geometric rule of one leg, swept over every pose ({@link Sweep}): in the field, out of the HIVE and FLOWER plates, own side.
 * On a FLOWER collect leg (shovel out) also the shovel: in the field, out of the HIVE and of every FLOWER but the one it collects.
 * Used by {@link RouteValidator}.
 */
final class LegSweeps {
    /** Rounding guard in inches, not a tuning value. */
    static final double EPS = 1e-9;

    final Sweep.Result bounds;
    final Sweep.Result hive;
    final Sweep.Result side;
    /** The whole robot outline stays {@code SIDE_LINE_MARGIN_IN} on our side of the center line (AUTO opponent interference). */
    final Sweep.Result sideBody;
    /**
     * One result per FLOWER plate (the keep-out around it). On a collect leg the FLOWER being collected is judged by its bare plate:
     * the front may touch it, never go over it.
     */
    final Sweep.Result[] flowers;
    /** Collect legs only (else never broken): the extended shovel leaves the field / enters the HIVE keep-out. */
    final Sweep.Result shovelBounds;
    final Sweep.Result shovelHive;
    /** Collect legs only: the extended shovel enters the keep-out of this FLOWER (never broken for the one it collects). */
    final Sweep.Result[] shovelFlowers;
    /** True if the leg was checked against the exact HIVE solid (lane under the HIVE) instead of the whole keep-out box. */
    final boolean underHive;

    private LegSweeps(Sweep.Result bounds, Sweep.Result hive, Sweep.Result side, Sweep.Result sideBody, Sweep.Result[] flowers,
                      Sweep.Result shovelBounds, Sweep.Result shovelHive, Sweep.Result[] shovelFlowers, boolean underHive) {
        this.bounds = bounds;
        this.hive = hive;
        this.side = side;
        this.sideBody = sideBody;
        this.flowers = flowers;
        this.shovelBounds = shovelBounds;
        this.shovelHive = shovelHive;
        this.shovelFlowers = shovelFlowers;
        this.underHive = underHive;
    }

    /** Sweeps every rule over one leg. {@code underHive} allows the lane under the HIVE. */
    static LegSweeps run(final AllianceField f, DrivePath leg, final boolean underHive) {
        return run(f, leg, null, underHive, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
    }

    /**
     * Like {@link #run(AllianceField, DrivePath, boolean)}, with the center-line margin {@code sideMargin} (in). With a
     * {@code collect}, the leg is one of its straight drives with the shovel out (no turn, so the bigger shovel shape is safe to sweep).
     */
    static LegSweeps run(final AllianceField f, DrivePath leg, FlowerCollectPlan collect, final boolean underHive, final double sideMargin) {
        final HiveSolid solid = f.model().hiveSolid();
        final double laneMargin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        // A wall may be touched, never entered.
        final double fieldTol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        final Rect field = f.fieldRect();
        final Rect hiveKeepOut = f.hiveKeepOut();

        // Each rule is a depth (above 0 = broken); Sweep checks it along the whole leg.
        Sweep.Result bounds = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return Footprint.of(p).signedOvershoot(field) - fieldTol - EPS;
            }
        });
        Sweep.Result hive = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                if (underHive) {
                    // the exact solid with the lane margin; the lane itself is open
                    return laneMargin - solid.signedGap(Footprint.of(p)) - EPS;
                }
                return -Footprint.of(p).signedGap(hiveKeepOut) - EPS;
            }
        });
        Sweep.Result side = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                return f.pastCenterLine(p.x) - EPS;
            }
        });
        Sweep.Result sideBody = Sweep.run(leg, new Sweep.Depth() {
            @Override
            public double at(Pose2 p) {
                // the corner deepest toward the other half, plus the margin (in)
                return f.bodyPastCenterLine(Footprint.of(p)) + sideMargin - EPS;
            }
        });
        int collected = collect == null ? -1 : collect.flower;
        Sweep.Result[] flowers = new Sweep.Result[f.flowerPlates().size()];
        for (int i = 0; i < flowers.length; i++) {
            // the FLOWER being collected: its bare plate (touching is fine); every other: the plate and its margin
            final Rect keepOut = i == collected ? f.flowerPlate(i) : f.flowerKeepOut(i);
            flowers[i] = Sweep.run(leg, new Sweep.Depth() {
                @Override
                public double at(Pose2 p) {
                    return -Footprint.of(p).signedGap(keepOut) - EPS;
                }
            });
        }
        Sweep.Result shovelBounds = new Sweep.Result();
        Sweep.Result shovelHive = new Sweep.Result();
        Sweep.Result[] shovelFlowers = new Sweep.Result[flowers.length];
        for (int i = 0; i < shovelFlowers.length; i++) {
            shovelFlowers[i] = new Sweep.Result();
        }
        if (collect != null) {
            shovelBounds = Sweep.run(leg, new Sweep.Depth() {
                @Override
                public double at(Pose2 p) {
                    return Footprint.shovelOut(p).signedOvershoot(field) - fieldTol - EPS;
                }
            });
            shovelHive = Sweep.run(leg, new Sweep.Depth() {
                @Override
                public double at(Pose2 p) {
                    return -Footprint.shovelOut(p).signedGap(hiveKeepOut) - EPS;
                }
            });
            for (int i = 0; i < shovelFlowers.length; i++) {
                if (i == collected) {
                    continue;       // the shovel goes under this FLOWER on purpose
                }
                final Rect keepOut = f.flowerKeepOut(i);
                shovelFlowers[i] = Sweep.run(leg, new Sweep.Depth() {
                    @Override
                    public double at(Pose2 p) {
                        return -Footprint.shovelOut(p).signedGap(keepOut) - EPS;
                    }
                });
            }
        }
        return new LegSweeps(bounds, hive, side, sideBody, flowers, shovelBounds, shovelHive, shovelFlowers, underHive);
    }

    /** Every result: the fixed rules first, then one per FLOWER. */
    private List<Sweep.Result> all() {
        List<Sweep.Result> all = new ArrayList<Sweep.Result>(Arrays.asList(bounds, hive, side, sideBody, shovelBounds, shovelHive));
        all.addAll(Arrays.asList(flowers));
        all.addAll(Arrays.asList(shovelFlowers));
        return all;
    }

    /** The pose where a sweep gave up because the heading jumps ({@link Sweep.Result#unprovable}), or null if all are proven. */
    Pose2 unprovablePose() {
        for (Sweep.Result r : all()) {
            if (r.unprovable) {
                return r.unprovablePose;
            }
        }
        return null;
    }

    /** True if any rule is broken anywhere on the leg. */
    boolean broken() {
        for (Sweep.Result r : all()) {
            if (r.broken()) {
                return true;
            }
        }
        return false;
    }

    /** The first broken rule in plain words, or an empty string if none is broken. */
    String firstProblem() {
        if (bounds.broken()) {
            return "the robot would leave the field (by up to " + oneDecimal(bounds.worst + AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN) + " in)";
        }
        if (hive.broken()) {
            return "the robot would run into the HIVE keep-out";
        }
        if (side.broken()) {
            return "the robot center would cross the center line into the opponent half (G402)";
        }
        if (sideBody.broken()) {
            return "the robot would reach over the center line into the opponent half (G402)";
        }
        for (int i = 0; i < flowers.length; i++) {
            if (flowers[i].broken()) {
                return "the robot would run into the plate of FLOWER " + (i + 1);
            }
        }
        if (shovelBounds.broken()) {
            return "the extended shovel would leave the field";
        }
        if (shovelHive.broken()) {
            return "the extended shovel would run into the HIVE keep-out";
        }
        for (int i = 0; i < shovelFlowers.length; i++) {
            if (shovelFlowers[i].broken()) {
                return "the extended shovel would run into the plate of FLOWER " + (i + 1);
            }
        }
        return "";
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
