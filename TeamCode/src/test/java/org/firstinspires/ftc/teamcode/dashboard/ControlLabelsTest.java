package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import com.kinetic.Kinetic;
import com.kinetic.KineticControls;
import com.kinetic.KineticRoles;
import com.kinetic.core.Json;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings;

/**
 * Tests {@link ControlLabels}: one map per OpMode with the Driver Station name, every button from {@code Controls} on the
 * right gamepad, inside Kinetic's limits, and nothing sent in competition mode. Reads the published JSON back.
 */
public class ControlLabelsTest {
    /** Kinetic's control ids (KineticControls.IDS, which tests cannot see). */
    private static final Set<String> IDS = new HashSet<String>(Arrays.asList(
            "a", "b", "x", "y", "dpad_up", "dpad_down", "dpad_left", "dpad_right", "left_bumper", "right_bumper",
            "left_trigger", "right_trigger", "back", "start", "guide", "left_stick_button", "right_stick_button",
            "left_stick", "right_stick", "left_stick_x", "left_stick_y", "right_stick_x", "right_stick_y", "touchpad"));
    private static final Set<String> MODES = new HashSet<String>(Arrays.asList(
            KineticControls.PRESS, KineticControls.HOLD, KineticControls.TOGGLE, KineticControls.AXIS, KineticControls.OTHER));
    /** Kinetic's limits: action and note length (characters) and bindings per map. */
    private static final int MAX_ACTION = 80;
    private static final int MAX_NOTE = 200;
    private static final int MAX_BINDINGS = 64;

    private static final Button INTAKE = Controls.INTAKE_BUTTON;

    @After
    public void restore() {
        Kinetic.competitionMode(false);
        Controls.INTAKE_BUTTON = INTAKE;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** The published map as parsed JSON. */
    private static Map<String, Object> map(String name) {
        Topic t = KineticCore.get().topics().get(KineticControls.TOPIC_PREFIX + name);
        assertNotNull(name + " was published", t);
        assertEquals(name + " role", KineticRoles.CONTROL_MAP, t.meta().get("role"));
        return Json.parseObject(String.valueOf(t.value()));
    }

    /** The raw JSON text of a published map. */
    private static String json(String name) {
        return String.valueOf(KineticCore.get().topics().get(KineticControls.TOPIC_PREFIX + name).value());
    }

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> bindings(Map<String, Object> m) {
        return (List<Map<String, Object>>) m.get("bindings");
    }

    /** The binding of one gamepad and control (no held controls), or null. */
    private static Map<String, Object> find(Map<String, Object> m, int pad, String control) {
        for (Map<String, Object> b : bindings(m)) {
            if (((Number) b.get("pad")).intValue() == pad && control.equals(b.get("control")) && b.get("with") == null) {
                return b;
            }
        }
        return null;
    }

    private static Map<String, Object> mustFind(Map<String, Object> m, int pad, Button button) {
        return mustFind(m, pad, ControlLabels.id(button));
    }

    private static Map<String, Object> mustFind(Map<String, Object> m, int pad, String control) {
        Map<String, Object> b = find(m, pad, control);
        assertNotNull(m.get("name") + ": gamepad " + pad + " " + control, b);
        return b;
    }

    /** Finds a main-source file whether tests start in TeamCode or in the repository root. */
    private static String source(String relative) throws IOException {
        String path = "org/firstinspires/ftc/teamcode/" + relative;
        File f = new File("src/main/java/" + path);
        if (!f.isFile()) {
            f = new File("TeamCode/src/main/java/" + path);
        }
        assertTrue("Cannot find " + relative + " from " + new File(".").getAbsolutePath(), f.isFile());
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    // ------------------------------------------------------------------------------------------------ tests

    /** Situation: each OpMode's @TeleOp / @Autonomous line read as text. Expected: its name equals the map name. */
    @Test
    public void mapNamesEqualTheDriverStationNames() throws IOException {
        Map<String, String> files = new HashMap<String, String>();
        files.put(ControlLabels.MANUAL_TELEOP, "opmodes/teleop/ManualTeleOp.java");
        files.put(ControlLabels.AUTO_ROUTE_PICKER, "opmodes/auto/AutoRoutePicker.java");
        files.put(ControlLabels.BIOBUZZ_ROBOT, "opmodes/teleop/BioBuzzRobot.java");
        files.put(ControlLabels.SHOOTER_TUNER, "opmodes/diagnostics/ShooterTuner.java");
        files.put(ControlLabels.ROBOT_CHECK, "opmodes/diagnostics/RobotCheckOpMode.java");
        files.put(ControlLabels.LIMELIGHT_DIAGNOSTIC, "opmodes/diagnostics/LimelightDiagnostic.java");
        files.put(ControlLabels.GATE_SERVO_SETUP, "opmodes/diagnostics/GateServoSetup.java");
        files.put(ControlLabels.SHOVEL_SERVO_SETUP, "opmodes/diagnostics/ShovelServoSetup.java");
        Pattern name = Pattern.compile("@(?:TeleOp|Autonomous)\\(name\\s*=\\s*\"([^\"]+)\"");
        assertEquals(files.size(), ControlLabels.all().size());
        for (ControlLabels.Sheet s : ControlLabels.all()) {
            String file = files.get(s.name);
            assertNotNull("no OpMode file listed for " + s.name, file);
            Matcher m = name.matcher(source(file));
            assertTrue("no @TeleOp / @Autonomous name in " + file, m.find());
            assertEquals(file, m.group(1), s.name);
        }
    }

    /** Situation: publishAll with the shipped buttons. Expected: Manual TeleOp has every Controls button it uses, on the right gamepads. */
    @Test
    public void manualTeleOpListsEveryButtonItUses() {
        ControlLabels.publishAll();
        Map<String, Object> m = map(ControlLabels.MANUAL_TELEOP);
        assertEquals("Manual TeleOp", m.get("name"));
        assertEquals("Manual TeleOp", m.get("opMode"));
        // Either gamepad (ManualMechanisms and the speed buttons).
        Button[] either = {Controls.INTAKE_BUTTON, Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                Controls.REVERSE_INTAKE_BUTTON, Controls.SHOVEL_BUTTON, Controls.SLOW_MODE_BUTTON,
                Controls.SPEED_UP_BUTTON, Controls.SPEED_DOWN_BUTTON, Controls.SPEED_RESET_BUTTON};
        for (Button b : either) {
            mustFind(m, 1, b);
            mustFind(m, 2, b);
        }
        // Gamepad 1 only.
        assertNull(find(m, 2, ControlLabels.id(Controls.DRIVE_MODE_BUTTON)));
        assertNull(find(m, 2, ControlLabels.id(Controls.HEADING_RESET_BUTTON)));
        assertEquals(KineticControls.PRESS, mustFind(m, 1, Controls.DRIVE_MODE_BUTTON).get("mode"));
        assertEquals(KineticControls.HOLD, mustFind(m, 1, Controls.HEADING_RESET_BUTTON).get("mode"));
        // Hard-wired: sticks on gamepad 1, shoot trigger on both.
        assertEquals(KineticControls.AXIS, mustFind(m, 1, "left_stick").get("mode"));
        assertEquals(KineticControls.AXIS, mustFind(m, 1, "right_stick_x").get("mode"));
        assertNull(find(m, 2, "left_stick"));
        assertEquals(KineticControls.HOLD, mustFind(m, 1, "right_trigger").get("mode"));
        assertEquals(KineticControls.HOLD, mustFind(m, 2, "right_trigger").get("mode"));
        assertTrue(String.valueOf(mustFind(m, 1, "right_trigger").get("action")).startsWith("SHOOT"));
        assertEquals(KineticControls.HOLD, mustFind(m, 1, Controls.INTAKE_BUTTON).get("mode"));
    }

    /** Situation: publishAll. Expected: the Auto Route Picker map has all seven INIT buttons, the set buttons naming the sets. */
    @Test
    public void autoRoutePickerListsTheSetRouteAndAllianceButtons() {
        ControlLabels.publishAll();
        Map<String, Object> m = map(ControlLabels.AUTO_ROUTE_PICKER);
        for (Button b : new Button[] {Controls.MENU_PREVIOUS_SET_BUTTON, Controls.MENU_NEXT_SET_BUTTON, Controls.MENU_PREVIOUS_ROUTE_BUTTON,
                Controls.MENU_NEXT_ROUTE_BUTTON, Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON, Controls.MENU_PARK_SIDE_BUTTON}) {
            mustFind(m, 1, b);
        }
        Map<String, Object> park = mustFind(m, 1, Controls.MENU_PARK_SIDE_BUTTON);
        assertTrue(String.valueOf(park), String.valueOf(park.get("action")).contains("Park") && String.valueOf(park.get("note")).contains("LEFT / RIGHT"));
        Map<String, Object> next = mustFind(m, 1, Controls.MENU_NEXT_SET_BUTTON);
        assertTrue(String.valueOf(next), String.valueOf(next.get("action")).contains("set"));
        assertTrue(String.valueOf(next), String.valueOf(next.get("note")).contains("PARTNER TIP"));
    }

    /** Situation: publishAll. Expected: every map is sent and stays inside Kinetic's limits with known controls and modes. */
    @Test
    public void everyMapStaysInsideKineticLimits() {
        ControlLabels.publishAll();
        for (ControlLabels.Sheet s : ControlLabels.all()) {
            // Check the labels before Kinetic sees them (Kinetic cuts long text and drops extra bindings).
            List<ControlLabels.Entry> entries = s.entries();
            assertTrue(s.name + " has " + entries.size() + " bindings", entries.size() <= MAX_BINDINGS);
            for (ControlLabels.Entry e : entries) {
                String action = e.action();
                assertTrue(s.name + " " + action + " is " + action.length() + " characters",
                        action.trim().length() <= MAX_ACTION);
                assertTrue(s.name + " note on " + action, e.note == null || e.note.trim().length() <= MAX_NOTE);
            }
            Map<String, Object> m = map(s.name);
            assertEquals(s.name, m.get("opMode"));
            List<Map<String, Object>> list = bindings(m);
            assertFalse(s.name + " has labels", list.isEmpty());
            for (Map<String, Object> b : list) {
                String where = s.name + " " + b;
                int pad = ((Number) b.get("pad")).intValue();
                assertTrue(where, pad == 1 || pad == 2);
                assertTrue(where, IDS.contains(b.get("control")));
                if (b.get("with") != null) {
                    for (Object w : (List<?>) b.get("with")) {
                        assertTrue(where, IDS.contains(w));
                    }
                }
                String action = String.valueOf(b.get("action"));
                assertFalse(where, action.trim().isEmpty());
                assertTrue(where, MODES.contains(b.get("mode")));
            }
        }
    }

    /** Situation: BioBuzzRobot uses the shoot button in INIT (start pose) and after PLAY (auto-score). Expected: one merged line. */
    @Test
    public void aButtonUsedInInitAndPlayGetsOneLine() {
        ControlLabels.publishAll();
        Map<String, Object> m = map(ControlLabels.BIOBUZZ_ROBOT);
        Map<String, Object> shoot = mustFind(m, 1, Controls.SHOOT_BUTTON);
        String action = String.valueOf(shoot.get("action"));
        assertTrue(action, action.startsWith("Auto-score"));
        assertTrue(action, action.contains("; INIT: Next START POSE choice"));
        assertNull("works after PLAY too", shoot.get("initOnly"));
        assertEquals(KineticControls.HOLD, shoot.get("mode"));
        // Auto Route Picker: the whole menu is INIT only.
        for (Map<String, Object> b : bindings(map(ControlLabels.AUTO_ROUTE_PICKER))) {
            assertEquals(String.valueOf(b), Boolean.TRUE, b.get("initOnly"));
        }
    }

    /** Situation: the merge rules on their own. Expected: play first, INIT after; INIT only alone; mixed modes = other. */
    @Test
    public void sheetMergesLabelsOnOneControl() {
        ControlLabels.Sheet s = new ControlLabels.Sheet("test");
        s.init("dpad_up", "Next pose", null);
        s.driver("dpad_up", "Auto-score", KineticControls.HOLD, "Let go to stop.");
        s.init("dpad_left", "Alliance RED", null);
        s.driver("a", "Intake", KineticControls.HOLD, null);
        s.driver("a", "Speed up", KineticControls.PRESS, null);
        s.driver(null, "skipped", KineticControls.PRESS, null);
        List<ControlLabels.Entry> list = s.entries();
        assertEquals(3, list.size());
        ControlLabels.Entry up = list.get(0);
        assertEquals("Auto-score; INIT: Next pose", up.action());
        assertEquals(KineticControls.HOLD, up.mode());
        assertFalse(up.initOnly());
        assertEquals("Let go to stop.", up.note);
        ControlLabels.Entry left = list.get(1);
        assertEquals("Alliance RED", left.action());
        assertTrue(left.initOnly());
        assertEquals(KineticControls.PRESS, left.mode());
        ControlLabels.Entry a = list.get(2);
        assertEquals("Intake / Speed up", a.action());
        assertEquals(KineticControls.OTHER, a.mode());
    }

    /** Situation: the intake button is moved to the Xbox button. Expected: the label moves with it. */
    @Test
    public void labelsFollowAButtonChange() {
        Controls.INTAKE_BUTTON = Button.GUIDE;
        ControlLabels.publishAll();
        Map<String, Object> m = map(ControlLabels.MANUAL_TELEOP);
        assertTrue(String.valueOf(mustFind(m, 1, "guide").get("action")).startsWith("INTAKE"));
        assertTrue(String.valueOf(mustFind(m, 2, "guide").get("action")).startsWith("INTAKE"));
        for (Map<String, Object> b : bindings(m)) {
            if (!"guide".equals(b.get("control"))) {
                assertFalse(String.valueOf(b), String.valueOf(b.get("action")).startsWith("INTAKE"));
            }
        }
    }

    /** Situation: competition mode on, then a button change and publishAll. Expected: the published map does not change. */
    @Test
    public void competitionModeSendsNothing() {
        ControlLabels.publishAll();
        String before = json(ControlLabels.MANUAL_TELEOP);
        Kinetic.competitionMode(true);
        Controls.INTAKE_BUTTON = Button.GUIDE;
        ControlLabels.publishAll();
        assertEquals(before, json(ControlLabels.MANUAL_TELEOP));
    }

    /** Situation: the two TeleOp maps and the booklet's controller table. Expected: the same controls, gamepads and actions. */
    @Test
    public void teleOpMapsAreTheBookletTable() {
        for (ControllerBindings.OpMode m : ControllerBindings.OpMode.values()) {
            ControlLabels.Sheet sheet = null;
            for (ControlLabels.Sheet s : ControlLabels.all()) {
                if (s.name.equals(m.driverStationName)) {
                    sheet = s;
                }
            }
            assertNotNull(m.driverStationName, sheet);
            Map<String, ControlLabels.Entry> entries = new HashMap<String, ControlLabels.Entry>();
            for (ControlLabels.Entry e : sheet.entries()) {
                entries.put(e.pad + ":" + e.control, e);
            }
            Set<String> expected = new HashSet<String>();
            for (int pad = 1; pad <= 2; pad++) {
                for (ControllerBindings.Binding b : ControllerBindings.forPad(m, pad)) {
                    String key = pad + ":" + b.control.kineticId();
                    expected.add(key);
                    ControlLabels.Entry e = entries.get(key);
                    assertNotNull(m.driverStationName + " has no label for " + b, e);
                    assertTrue(b + " vs " + e.action(), e.action().contains(b.action));
                    if (b.phase == ControllerBindings.Phase.PLAY) {
                        assertFalse(b + " works after PLAY", e.initOnly());
                    }
                }
            }
            assertEquals(m.driverStationName + " labels", expected, entries.keySet());
        }
    }

    /** Situation: small numbers in labels. Expected: no useless ".0". Button ids are Kinetic ids. */
    @Test
    public void numbersAndIdsAreWrittenPlainly() {
        assertEquals("25", ControlLabels.num(25.0));
        assertEquals("0.5", ControlLabels.num(0.5));
        assertNull(ControlLabels.id(null));
        for (Button b : Button.values()) {
            assertTrue(b.name(), IDS.contains(ControlLabels.id(b)));
        }
    }
}
