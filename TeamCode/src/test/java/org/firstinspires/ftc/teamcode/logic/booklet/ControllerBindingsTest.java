package org.firstinspires.ftc.teamcode.logic.booklet;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Control;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Mode;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Pad;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Phase;

/**
 * The one controller table ({@link ControllerBindings}) must say what the two TeleOps really read, and docs/CONTROLS.md must
 * show the same rows. Reads the OpMode code and the doc as text.
 */
public class ControllerBindingsTest {
    private static final String TELEOP = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/";
    private static final Button INTAKE = Controls.INTAKE_BUTTON;

    @After
    public void restore() {
        Controls.INTAKE_BUTTON = INTAKE;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    static String read(String relativeToRepoRoot) throws IOException {
        File a = new File("../" + relativeToRepoRoot);
        File use = a.exists() ? a : new File(relativeToRepoRoot);
        if (!use.exists()) {
            throw new AssertionError("Cannot find " + relativeToRepoRoot + " from " + new File(".").getAbsolutePath());
        }
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8).replace("\r\n", "\n");
    }

    private static String opModeSource(OpMode m) throws IOException {
        return read(TELEOP + (m == OpMode.BIOBUZZ_ROBOT ? "BioBuzzRobot.java" : "ManualTeleOp.java"));
    }

    private static String mechanisms() throws IOException {
        return read(TELEOP + "ManualMechanisms.java");
    }

    /** The Controls field name of a row ("" for the sticks). */
    private static String field(Binding b) {
        return b.setting.isEmpty() ? "" : b.setting.substring("Controls.".length());
    }

    /** True when the OpMode reads this Controls button on either gamepad. */
    private static boolean readOnEither(String src, String mech, String field) {
        boolean viaMechanisms = (mech.contains("held(driver, operator, Controls." + field + ")")
                && src.contains("mechanisms.update(gamepad1, gamepad2"))
                || Pattern.compile("mechanisms\\.update\\(gamepad1, gamepad2, [^;]*Controls\\." + field + "\\)").matcher(src).find();
        boolean viaHelpers = src.contains("pressedAny(Controls." + field + ")")
                || Pattern.compile("pressedOnEither\\([^;]*Controls\\." + field + "\\)").matcher(src).find();
        return viaMechanisms || viaHelpers;
    }

    private static String padWord(Binding b) {
        return b.phase == Phase.INIT || b.pad == Pad.ONE ? "1" : "Either";
    }

    // ------------------------------------------------------------------------------------------------ the table and the code

    /** Situation: every row with a setting. Expected: it names a real Controls button, and the row is on that button. */
    @Test
    public void everySettingIsTheControlsButtonOfItsRow() throws Exception {
        for (OpMode m : OpMode.values()) {
            for (Binding b : ControllerBindings.of(m)) {
                if (b.setting.isEmpty()) {
                    assertTrue(b + " has no setting, so it must be wired in the code",
                            b.control == Control.LEFT_STICK || b.control == Control.RIGHT_STICK_X);
                    continue;
                }
                assertTrue(b.setting, b.setting.startsWith("Controls."));
                Button button = (Button) Controls.class.getField(field(b)).get(null);
                assertEquals(b.toString(), Control.of(button), b.control);
            }
        }
    }

    /** Situation: rows on gamepad 1 only, and rows on either gamepad. Expected: the OpMode reads them exactly that way. */
    @Test
    public void everyRowIsReadOnTheGamepadItSays() throws IOException {
        String mech = mechanisms();
        for (OpMode m : OpMode.values()) {
            String src = opModeSource(m);
            for (Binding b : ControllerBindings.of(m)) {
                String f = field(b);
                if (f.isEmpty()) {
                    continue;
                }
                if (b.pad == Pad.ONE) {
                    assertTrue(b + ": " + m.driverStationName + " must read GamepadButtons.pressed(gamepad1, Controls." + f + ")",
                            src.contains("GamepadButtons.pressed(gamepad1, Controls." + f + ")"));
                    assertFalse(b + " is read on gamepad 2 too: the table must say Either", readOnEither(src, mech, f));
                } else {
                    assertTrue(b + ": " + m.driverStationName + " must read Controls." + f + " on both gamepads", readOnEither(src, mech, f));
                }
            }
        }
    }

    /** Situation: every Controls button the OpMode reads. Expected: each has a row in the table. */
    @Test
    public void everyButtonTheOpModeReadsHasARow() throws IOException {
        Pattern read = Pattern.compile("(?:GamepadButtons\\.pressed\\(gamepad[12], |pressedAny\\(|pressedOnEither\\([^;]*?|mechanisms\\.update\\(gamepad1, gamepad2, [^;]*?)Controls\\.(\\w+_BUTTON)\\)");
        Pattern held = Pattern.compile("held\\(driver, operator, Controls\\.(\\w+_BUTTON)\\)");
        String mech = mechanisms();
        for (OpMode m : OpMode.values()) {
            String src = opModeSource(m);
            Set<String> fields = new TreeSet<String>();
            Matcher r = read.matcher(src);
            while (r.find()) {
                fields.add(r.group(1));
            }
            if (src.contains("mechanisms.update(gamepad1, gamepad2")) {
                Matcher h = held.matcher(mech);
                while (h.find()) {
                    fields.add(h.group(1));
                }
            }
            assertFalse(m + " reads buttons", fields.isEmpty());
            Set<String> table = new TreeSet<String>();
            for (Binding b : ControllerBindings.of(m)) {
                table.add(field(b));
            }
            for (String f : fields) {
                assertTrue(m.driverStationName + " reads Controls." + f + " but the booklet table has no row for it", table.contains(f));
            }
        }
    }

    /**
     * Situation: the sticks and the triggers. Expected: sticks on gamepad 1; the triggers are Controls buttons, never read raw. BioBuzzRobot:
     * RT auto-score and LT FLOWER collect on gamepad 1, D-pad up shoots by hand on either. Manual TeleOp: RT shoots and LT puts the shovel out, on either.
     */
    @Test
    public void sticksAndTriggersAreWhereTheTableSays() throws IOException {
        String mech = mechanisms();
        assertFalse(mech.contains("right_trigger"));
        assertFalse(mech.contains("left_trigger"));
        for (OpMode m : OpMode.values()) {
            String src = opModeSource(m);
            assertTrue(src.contains("gamepad1.left_stick_x"));
            assertTrue(src.contains("gamepad1.left_stick_y"));
            assertTrue(src.contains("gamepad1.right_stick_x"));
            assertFalse(src.contains("gamepad2.left_stick"));
            assertFalse(src.contains("gamepad2.right_stick"));
            assertFalse(src.contains("left_trigger"));
            assertFalse(src.contains("right_trigger"));
            assertTrue(src.contains("mechanisms.update(gamepad1, gamepad2"));
            assertEquals(Pad.ONE, row(m, Phase.PLAY, Control.LEFT_STICK).pad);
            assertEquals(Pad.ONE, row(m, Phase.PLAY, Control.RIGHT_STICK_X).pad);
        }
        OpMode bio = OpMode.BIOBUZZ_ROBOT;
        assertEquals("BioBuzzRobot: RT = auto-score", "Controls.SHOOT_BUTTON", row(bio, Phase.PLAY, Control.RIGHT_TRIGGER).setting);
        assertEquals(Pad.ONE, row(bio, Phase.PLAY, Control.RIGHT_TRIGGER).pad);
        assertEquals("BioBuzzRobot: LT = FLOWER collect", "Controls.FLOWER_BUTTON", row(bio, Phase.PLAY, Control.LEFT_TRIGGER).setting);
        assertEquals(Pad.ONE, row(bio, Phase.PLAY, Control.LEFT_TRIGGER).pad);
        assertEquals("BioBuzzRobot: D-pad up = shoot by hand", "Controls.HAND_SHOOT_BUTTON", row(bio, Phase.PLAY, Control.DPAD_UP).setting);
        assertEquals(Pad.EITHER, row(bio, Phase.PLAY, Control.DPAD_UP).pad);
        OpMode manual = OpMode.MANUAL_TELEOP;
        assertEquals("Manual TeleOp: RT shoots", "Controls.MANUAL_SHOOT_BUTTON", row(manual, Phase.PLAY, Control.RIGHT_TRIGGER).setting);
        assertEquals(Pad.EITHER, row(manual, Phase.PLAY, Control.RIGHT_TRIGGER).pad);
        assertEquals("Manual TeleOp: LT = shovel out + intake", "Controls.SHOVEL_BUTTON", row(manual, Phase.PLAY, Control.LEFT_TRIGGER).setting);
        assertEquals(Pad.EITHER, row(manual, Phase.PLAY, Control.LEFT_TRIGGER).pad);
    }

    private static Binding row(OpMode m, Phase phase, Control c) {
        for (Binding b : ControllerBindings.of(m)) {
            if (b.phase == phase && b.control == c) {
                return b;
            }
        }
        fail(m + " has no " + phase + " row for " + c);
        return null;
    }

    /** Situation: one control twice in the same phase. Expected: never (the drawing has one callout per control and phase). */
    @Test
    public void eachControlHasOneRowPerPhase() {
        for (OpMode m : OpMode.values()) {
            Set<String> seen = new TreeSet<String>();
            for (Binding b : ControllerBindings.of(m)) {
                assertTrue("two rows for " + b, seen.add(b.phase + ":" + b.control));
                assertFalse(b.toString(), b.action.trim().isEmpty());
            }
        }
    }

    /** Situation: the intake moved to the Xbox button. Expected: the table follows Controls (it is not a copy). */
    @Test
    public void theTableFollowsAButtonChange() {
        Controls.INTAKE_BUTTON = Button.GUIDE;
        for (OpMode m : OpMode.values()) {
            assertTrue(row(m, Phase.PLAY, Control.GUIDE).action.startsWith("INTAKE"));
            assertTrue(ControllerBindings.unused(m).contains(Control.RIGHT_BUMPER));
        }
    }

    /** Situation: the gamepad 2 view. Expected: only Either rows, never an INIT row. */
    @Test
    public void gamepad2HasOnlyTheEitherRows() {
        for (OpMode m : OpMode.values()) {
            List<Binding> pad2 = ControllerBindings.forPad(m, 2);
            assertFalse(pad2.isEmpty());
            for (Binding b : pad2) {
                assertEquals(b.toString(), Pad.EITHER, b.pad);
                assertEquals(b.toString(), Phase.PLAY, b.phase);
            }
            assertEquals(ControllerBindings.of(m).size(), ControllerBindings.forPad(m, 1).size());
        }
    }

    // ------------------------------------------------------------------------------------------------ docs/CONTROLS.md

    /** One table row of docs/CONTROLS.md split into its controls. */
    private static final class DocRow {
        final Phase phase;
        final String pad;
        final List<Control> controls = new ArrayList<Control>();
        final Mode mode;
        final String settings;
        final String line;

        DocRow(String line) {
            this.line = line;
            String[] cells = cells(line);
            this.phase = cells.length == 3 ? Phase.INIT : Phase.PLAY;
            this.pad = cells.length == 3 ? "1" : cells[1];
            this.settings = cells[cells.length - 1];
            String c = cells[0].replace("**", "");
            this.mode = c.contains("(hold") ? Mode.HOLD : c.contains("(press") ? Mode.PRESS : null;
            c = c.replaceAll("\\([^)]*\\)", "").trim();
            if (c.startsWith("Left stick")) {
                controls.add(Control.LEFT_STICK);
            } else if (c.startsWith("Right stick")) {
                controls.add(Control.RIGHT_STICK_X);
            } else {
                String prefix = "";
                for (String tok : c.split("[,/]")) {
                    String t = tok.trim();
                    if (t.startsWith("D-pad ")) {
                        prefix = "D-pad ";
                    } else if (t.matches("up|down|left|right")) {
                        t = prefix + t;
                    }
                    controls.add(byShortName(t, line));
                }
            }
        }

        private static String[] cells(String line) {
            String inner = line.trim();
            inner = inner.substring(1, inner.length() - 1);
            String[] parts = inner.split("\\|", -1);
            for (int i = 0; i < parts.length; i++) {
                parts[i] = parts[i].trim();
            }
            return parts;
        }

        private static Control byShortName(String name, String line) {
            for (Control c : Control.values()) {
                if (c.shortName.equals(name)) {
                    return c;
                }
            }
            throw new AssertionError("docs/CONTROLS.md: unknown control '" + name + "' in " + line);
        }
    }

    private static List<DocRow> docRows(String heading) throws IOException {
        String doc = read("docs/CONTROLS.md");
        int start = doc.indexOf("## " + heading);
        assertTrue("docs/CONTROLS.md has no section " + heading, start >= 0);
        int end = doc.indexOf("\n## ", start + 3);
        String section = doc.substring(start, end < 0 ? doc.length() : end);
        List<DocRow> rows = new ArrayList<DocRow>();
        for (String line : section.split("\n")) {
            if (line.startsWith("|") && !line.startsWith("|---") && !line.startsWith("| Control |")) {
                rows.add(new DocRow(line));
            }
        }
        assertFalse(heading + " has table rows", rows.isEmpty());
        return rows;
    }

    private static String docHeading(OpMode m) {
        return m == OpMode.BIOBUZZ_ROBOT ? "\"BioBuzzRobot\" (the competition TeleOp)" : "\"Manual TeleOp\" (the backup TeleOp)";
    }

    /** Situation: the TeleOp tables of docs/CONTROLS.md. Expected: the same controls, phases and gamepads as the booklet table. */
    @Test
    public void controlsMdShowsTheSameRows() throws IOException {
        for (OpMode m : OpMode.values()) {
            Set<String> doc = new TreeSet<String>();
            for (DocRow r : docRows(docHeading(m))) {
                for (Control c : r.controls) {
                    assertTrue("docs/CONTROLS.md lists " + c.shortName + " twice: " + r.line, doc.add(r.phase + ":" + c.shortName + ":" + r.pad));
                }
            }
            Set<String> table = new TreeSet<String>();
            for (Binding b : ControllerBindings.of(m)) {
                table.add(b.phase + ":" + b.control.shortName + ":" + padWord(b));
            }
            assertEquals(m.driverStationName + ": docs/CONTROLS.md rows (phase:control:gamepad) vs ControllerBindings", table, doc);
        }
    }

    /** Situation: the hold / press words and the settings column. Expected: they agree with the table. */
    @Test
    public void controlsMdModesAndSettingsAgree() throws IOException {
        for (OpMode m : OpMode.values()) {
            List<DocRow> rows = docRows(docHeading(m));
            for (Binding b : ControllerBindings.of(m)) {
                DocRow r = null;
                for (DocRow d : rows) {
                    if (d.phase == b.phase && d.controls.contains(b.control)) {
                        r = d;
                    }
                }
                assertNotNull(b.toString(), r);
                if (r.mode != null) {
                    assertEquals(b + " vs " + r.line, b.mode, r.mode);
                }
                if (!b.setting.isEmpty()) {
                    assertTrue(b + ": the settings column must name " + field(b) + ": " + r.line,
                            r.settings.contains(field(b)) || r.settings.equals("as above"));
                }
            }
        }
    }
}
