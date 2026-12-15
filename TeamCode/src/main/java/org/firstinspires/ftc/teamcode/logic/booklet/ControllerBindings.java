package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;

/**
 * THE gamepad table of the two TeleOps: "BioBuzzRobot" (competition) and "Manual TeleOp" (backup). Buttons are read from
 * {@code Controls}, numbers from {@code BioBuzzConstants}, so a button moved in code moves here too.
 * Used by the drive team booklet (controller drawings) and by the Kinetic controller sheet (dashboard/ControlLabels).
 * ControllerBindingsTest checks it against the OpMode code and docs/CONTROLS.md.
 */
public final class ControllerBindings {
    private ControllerBindings() {
    }

    /** The two TeleOps, with their Driver Station names. */
    public enum OpMode {
        BIOBUZZ_ROBOT("BioBuzzRobot", "competition TeleOp"),
        MANUAL_TELEOP("Manual TeleOp", "backup TeleOp");

        /** The name in the OpMode's @TeleOp line (what the Driver Station lists). */
        public final String driverStationName;
        /** What it is for, in a few words. */
        public final String role;

        OpMode(String driverStationName, String role) {
            this.driverStationName = driverStationName;
            this.role = role;
        }
    }

    /** Which gamepad a control works on. */
    public enum Pad {
        /** Gamepad 1 (the driver) only. */
        ONE,
        /** Gamepad 1 and gamepad 2 (an optional second person). */
        EITHER
    }

    /** When a control works. */
    public enum Phase {
        /** During INIT (before PLAY). */
        INIT,
        /** After PLAY. */
        PLAY
    }

    /** How a control is used. */
    public enum Mode {
        HOLD("hold"),
        PRESS("press"),
        /** A stick: move it. */
        AXIS("move");

        /** The plain word, e.g. "hold". */
        public final String word;

        Mode(String word) {
            this.word = word;
        }
    }

    /** Every control on an Xbox-style gamepad. The buttons have the names of {@link Button}. */
    public enum Control {
        LEFT_STICK("Left stick"),
        RIGHT_STICK_X("Right stick"),
        LEFT_TRIGGER("LT"),
        RIGHT_TRIGGER("RT"),
        DPAD_UP("D-pad up"),
        DPAD_DOWN("D-pad down"),
        DPAD_LEFT("D-pad left"),
        DPAD_RIGHT("D-pad right"),
        A("A"),
        B("B"),
        X("X"),
        Y("Y"),
        LEFT_BUMPER("LB"),
        RIGHT_BUMPER("RB"),
        LEFT_STICK_BUTTON("LS"),
        RIGHT_STICK_BUTTON("RS"),
        BACK("View"),
        START("Menu"),
        GUIDE("Xbox button");

        /** The short name printed on the controller pages, e.g. "RB", "View". */
        public final String shortName;

        Control(String shortName) {
            this.shortName = shortName;
        }

        /** The control of a {@link Button} (same name). */
        public static Control of(Button b) {
            return valueOf(b.name());
        }

        /** The Kinetic control id: "dpad_up", "right_trigger", "left_stick", "right_stick_x". */
        public String kineticId() {
            return name().toLowerCase(Locale.ROOT);
        }
    }

    /** One row of the table: a control, where and when it works, and what it does. */
    public static final class Binding {
        public final OpMode opMode;
        public final Control control;
        public final Pad pad;
        public final Phase phase;
        public final Mode mode;
        /** What it does, short enough for a callout: "INTAKE: the roller pulls POLLEN in". */
        public final String action;
        /** More detail for the page, or "" ("Let go to stop."). */
        public final String note;
        /** The Controls field that picks the button ("Controls.SHOOT_BUTTON"), or "" for a control fixed in code (the sticks). */
        public final String setting;

        Binding(OpMode opMode, Control control, Pad pad, Phase phase, Mode mode, String action, String note, String setting) {
            this.opMode = opMode;
            this.control = control;
            this.pad = pad;
            this.phase = phase;
            this.mode = mode;
            this.action = action;
            this.note = note == null ? "" : note;
            this.setting = setting;
        }

        /** True if gamepad {@code number} (1 or 2) can use it. */
        public boolean worksOnPad(int number) {
            return number == 1 || pad == Pad.EITHER;
        }

        @Override
        public String toString() {
            return opMode.driverStationName + " " + phase + " " + control.shortName + " (" + mode.word + ", pad " + pad + "): " + action;
        }
    }

    // ------------------------------------------------------------------------------------------------ the table

    /** Every row of one OpMode: after PLAY first, then INIT. */
    public static List<Binding> of(OpMode opMode) {
        return opMode == OpMode.BIOBUZZ_ROBOT ? bioBuzzRobot() : manualTeleOp();
    }

    /** The rows gamepad {@code number} (1 or 2) can use. */
    public static List<Binding> forPad(OpMode opMode, int number) {
        List<Binding> out = new ArrayList<Binding>();
        for (Binding b : of(opMode)) {
            if (b.worksOnPad(number)) {
                out.add(b);
            }
        }
        return out;
    }

    /** The drive mode both TeleOps start in (Driving.FIELD_CENTRIC_START). */
    private static String startMode() {
        return BioBuzzConstants.Driving.FIELD_CENTRIC_START ? "field-centric" : "robot-centric";
    }

    /** "BioBuzzRobot": gamepad 1 drives, auto-scores, works FLOWERS and parks; hand shoot, intake and the jam buttons work on either gamepad. */
    public static List<Binding> bioBuzzRobot() {
        Table t = new Table(OpMode.BIOBUZZ_ROBOT);
        t.fixed(Control.LEFT_STICK, Pad.ONE, Mode.AXIS, "Drive (" + startMode() + " by default)",
                "While the robot drives itself, a hard push takes over; you then drive robot-centric until you let go of "
                        + Control.of(Controls.SHOOT_BUTTON).shortName + ", " + Control.of(Controls.FLOWER_BUTTON).shortName + " or "
                        + Control.of(Controls.PARK_BUTTON).shortName + ".");
        t.fixed(Control.RIGHT_STICK_X, Pad.ONE, Mode.AXIS, "Turn (right = clockwise)", "");
        t.play("SHOOT_BUTTON", Controls.SHOOT_BUTTON, Pad.ONE, Mode.HOLD, "Auto-score: drive, aim, shoot until you let go",
                "No time limit. " + jamButtons() + " cancels it.");
        t.play("FLOWER_BUTTON", Controls.FLOWER_BUTTON, Pad.ONE, Mode.HOLD, "FLOWER collect: line up, shovel out, take the POLLEN",
                "Come EMPTY (G407), within " + num(AutoAimSettings.FlowerAssist.MAX_RANGE_IN) + " in. Let go early: the shovel stays out until "
                        + "clear. Needs `Position: KNOWN`, else shovel by hand.");
        t.play("PARK_BUTTON", Controls.PARK_BUTTON, Pad.ONE, Mode.HOLD, "Park assist: drive into own LOADING ZONE",
                "Works only when the screen shows `Position: KNOWN`. Let go to stop.");
        t.play("HAND_SHOOT_BUTTON", Controls.HAND_SHOOT_BUTTON, Pad.EITHER, Mode.HOLD, "SHOOT by hand at " + BioBuzzConstants.Shooter.MANUAL_TARGET_TPS + " ticks/s",
                "The flywheel spins up to " + BioBuzzConstants.Shooter.MANUAL_TARGET_TPS + " ticks/s; the POLLEN feeds once it passes "
                        + BioBuzzConstants.Shooter.MANUAL_MIN_TPS + " ticks/s and the robot stands still. Let go: the flywheel brakes.");
        t.play("INTAKE_BUTTON", Controls.INTAKE_BUTTON, Pad.EITHER, Mode.HOLD, "INTAKE: the roller pulls POLLEN in", "");
        t.play("SLOW_MODE_BUTTON", Controls.SLOW_MODE_BUTTON, Pad.ONE, Mode.HOLD,
                "Slow drive (" + Math.round(BioBuzzConstants.Driving.SLOW_MODE_SCALE * 100.0) + "% speed)", "");
        t.play("DRIVE_MODE_BUTTON", Controls.DRIVE_MODE_BUTTON, Pad.ONE, Mode.PRESS, "Switch field-centric / robot-centric",
                "1 buzz = field, 2 blips = robot. Press it alone: with A or B it re-assigns the gamepad.");
        t.play("HEADING_RESET_BUTTON", Controls.HEADING_RESET_BUTTON, Pad.ONE, Mode.HOLD,
                headingReset(),
                "Only when no automatic feature runs.");
        jamAndReverse(t, "Also cancels auto-score.");
        t.init("ALLIANCE_RED_BUTTON", Controls.ALLIANCE_RED_BUTTON, "Alliance RED", "The gamepad light shows the alliance.");
        t.init("ALLIANCE_BLUE_BUTTON", Controls.ALLIANCE_BLUE_BUTTON, "Alliance BLUE", "The gamepad light shows the alliance.");
        t.init("SHOOT_BUTTON", Controls.SHOOT_BUTTON, "Next START POSE choice", "Order: NONE, AUTO, START PLACE (see the `START POSE` line). "
                + "START PLACE = middle of tile C1, front on the audience wall (BLUE: tile D6, rear wall).");
        return t.rows();
    }

    /** "Manual TeleOp": gamepad 1 drives; every mechanism button and the shoot speed work on either gamepad. */
    public static List<Binding> manualTeleOp() {
        Table t = new Table(OpMode.MANUAL_TELEOP);
        t.fixed(Control.LEFT_STICK, Pad.ONE, Mode.AXIS, BioBuzzConstants.Driving.FIELD_CENTRIC_START
                ? "Drive (field-centric by default; robot-centric if the gyro failed)"
                : "Drive (robot-centric by default; field-centric needs the gyro)", "");
        t.fixed(Control.RIGHT_STICK_X, Pad.ONE, Mode.AXIS, "Turn (right = clockwise)", "");
        t.play("MANUAL_SHOOT_BUTTON", Controls.MANUAL_SHOOT_BUTTON, Pad.EITHER, Mode.HOLD, "SHOOT: flywheel spins up, feeds when fast enough",
                "Let go: the flywheel brakes. " + jamButtons() + " (clear a jam) beats it.");
        t.play("INTAKE_BUTTON", Controls.INTAKE_BUTTON, Pad.EITHER, Mode.HOLD, "INTAKE: the roller pulls POLLEN in", "");
        t.play("SHOVEL_BUTTON", Controls.SHOVEL_BUTTON, Pad.EITHER, Mode.HOLD, "FLOWER shovel out + INTAKE",
                "Let go: the shovel stows, so back out of the FLOWER first. Come EMPTY (G407). " + jamButtons() + " and the reverse button still win.");
        t.play("SLOW_MODE_BUTTON", Controls.SLOW_MODE_BUTTON, Pad.EITHER, Mode.HOLD,
                "Slow drive (" + Math.round(BioBuzzConstants.Driving.SLOW_MODE_SCALE * 100.0) + "% speed)", "");
        t.play("SPEED_UP_BUTTON", Controls.SPEED_UP_BUTTON, Pad.EITHER, Mode.PRESS,
                "Shoot speed +" + num(BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS) + " ticks/s", "");
        t.play("SPEED_DOWN_BUTTON", Controls.SPEED_DOWN_BUTTON, Pad.EITHER, Mode.PRESS,
                "Shoot speed -" + num(BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS) + " ticks/s", "");
        t.play("SPEED_RESET_BUTTON", Controls.SPEED_RESET_BUTTON, Pad.EITHER, Mode.PRESS,
                "Shoot speed back to " + BioBuzzConstants.Shooter.MANUAL_TARGET_TPS + " ticks/s", "");
        t.play("DRIVE_MODE_BUTTON", Controls.DRIVE_MODE_BUTTON, Pad.ONE, Mode.PRESS, "Switch field-centric / robot-centric",
                "1 buzz = field, 2 blips = robot, long rumble = refused (no gyro).");
        t.play("HEADING_RESET_BUTTON", Controls.HEADING_RESET_BUTTON, Pad.ONE, Mode.HOLD,
                headingReset(),
                "Works in INIT too. Two blips = done.");
        jamAndReverse(t, "");
        return t.rows();
    }

    /** The jam and reverse buttons of ManualMechanisms (both TeleOps, either gamepad). */
    private static void jamAndReverse(Table t, String jamNote) {
        t.play("UNJAM_INDEXER_BUTTON", Controls.UNJAM_INDEXER_BUTTON, Pad.EITHER, Mode.HOLD, "Feeder backward slowly (clear a jam)", jamNote);
        t.play("UNJAM_SHOOTER_BUTTON", Controls.UNJAM_SHOOTER_BUTTON, Pad.EITHER, Mode.HOLD, "Flywheel backward slowly (clear a jam)",
                jamNote.isEmpty() ? "The flywheel stops when you let go." : "The flywheel stops when you let go. " + jamNote);
        t.play("REVERSE_INTAKE_BUTTON", Controls.REVERSE_INTAKE_BUTTON, Pad.EITHER, Mode.HOLD, "Intake roller backward (push POLLEN out)", "");
    }

    /** The heading reset, the same words in both TeleOps. */
    private static String headingReset() {
        return "Set heading: robot faces away from you (hold " + num(BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) + " s)";
    }

    /** The two jam buttons as text, for example "Y or B". */
    public static String jamButtons() {
        Button a = Controls.UNJAM_INDEXER_BUTTON;
        Button b = Controls.UNJAM_SHOOTER_BUTTON;
        return (a == null ? "?" : Control.of(a).shortName) + " or " + (b == null ? "?" : Control.of(b).shortName);
    }

    /** The controls of {@link Control} that no row of this OpMode uses, in enum order. */
    public static List<Control> unused(OpMode opMode) {
        List<Control> out = new ArrayList<Control>();
        for (Control c : Control.values()) {
            boolean used = false;
            for (Binding b : of(opMode)) {
                used |= b.control == c;
            }
            if (!used) {
                out.add(c);
            }
        }
        return out;
    }

    /** A number without a useless ".0": 25.0 -> "25", 0.5 -> "0.5". */
    static String num(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v);
    }

    /** Collects the rows of one OpMode; a button set to null in Controls is left out. */
    private static final class Table {
        private final OpMode opMode;
        private final List<Binding> playRows = new ArrayList<Binding>();
        private final List<Binding> initRows = new ArrayList<Binding>();

        Table(OpMode opMode) {
            this.opMode = opMode;
        }

        void fixed(Control c, Pad pad, Mode mode, String action, String note) {
            playRows.add(new Binding(opMode, c, pad, Phase.PLAY, mode, action, note, ""));
        }

        void play(String field, Button b, Pad pad, Mode mode, String action, String note) {
            if (b != null) {
                playRows.add(new Binding(opMode, Control.of(b), pad, Phase.PLAY, mode, action, note, "Controls." + field));
            }
        }

        /** Gamepad 1, one press during INIT. */
        void init(String field, Button b, String action, String note) {
            if (b != null) {
                initRows.add(new Binding(opMode, Control.of(b), Pad.ONE, Phase.INIT, Mode.PRESS, action, note, "Controls." + field));
            }
        }

        List<Binding> rows() {
            List<Binding> all = new ArrayList<Binding>(playRows);
            all.addAll(initRows);
            return Collections.unmodifiableList(all);
        }
    }
}
