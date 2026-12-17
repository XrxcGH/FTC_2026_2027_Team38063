package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.core.Json;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Our Kinetic layout (src/main/assets/kinetic/layout.json, served by the robot when no layout was uploaded): every tab
 * fits the 16 x 9 grid with no overlaps (1034 x 586 px: no scrolling at 1366 x 768), every card is one of 4 sizes with
 * at most one hero per tab, on the left, the tab names match DashboardHooks.TAB_*, each automatic tab mode is used once,
 * and every topic a card reads is one our code (or the Kinetic library) really sends.
 */
public class KineticLayoutTest {
    private static final int COLS = 16;
    private static final int ROWS = 9;
    /** The 4 card sizes {w, h} in cells: Hero, Wide, Tile, Panel. */
    private static final int[][] SIZES = {{8, 9}, {8, 3}, {4, 3}, {4, 6}};
    private static final String LAYOUT = "src/main/assets/kinetic/layout.json";
    /** Config keys that hold one topic name. */
    private static final String[] TOPIC_KEYS = {"topic", "fl", "fr", "bl", "br", "setpointTopic", "measTopic", "atSpeedTopic",
            "rangeTopic", "targetTopic", "actualTopic", "distanceTopic", "txTopic", "tyTopic", "validTopic"};

    private static File file(String rel) {
        File a = new File(rel);
        return a.exists() ? a : new File("TeamCode/" + rel);
    }

    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> tabs() throws IOException {
        Map<String, Object> layout = (Map<String, Object>) Json.parse(read(file(LAYOUT)));
        assertEquals(1, ((Number) layout.get("version")).intValue());
        return (List<Map<String, Object>>) layout.get("tabs");
    }

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> widgets(Map<String, Object> tab) {
        return (List<Map<String, Object>>) tab.get("widgets");
    }

    private static int num(Map<String, Object> w, String key) {
        return ((Number) w.get(key)).intValue();
    }

    @Test
    public void everyTabFitsTheGridWithNoOverlaps() throws IOException {
        Set<String> ids = new HashSet<>();
        for (Map<String, Object> tab : tabs()) {
            Map<String, String> used = new HashMap<>();
            for (Map<String, Object> w : widgets(tab)) {
                String id = (String) w.get("id");
                assertTrue("one id per card: " + id, ids.add(id));
                int x = num(w, "x"), y = num(w, "y"), wd = num(w, "w"), ht = num(w, "h");
                assertTrue(tab.get("name") + "/" + id + " inside the 16 x 9 grid", x >= 0 && y >= 0 && x + wd <= COLS && y + ht <= ROWS);
                for (int i = x; i < x + wd; i++) {
                    for (int j = y; j < y + ht; j++) {
                        String other = used.put(i + "," + j, id);
                        assertTrue(tab.get("name") + ": " + id + " overlaps " + other, other == null);
                    }
                }
            }
        }
    }

    @Test
    public void everyCardIsOneOfFourSizesWithOneHeroOnTheLeft() throws IOException {
        for (Map<String, Object> tab : tabs()) {
            int heroes = 0;
            for (Map<String, Object> w : widgets(tab)) {
                String where = tab.get("name") + "/" + w.get("id");
                int wd = num(w, "w"), ht = num(w, "h");
                boolean known = false;
                for (int[] s : SIZES) {
                    known |= s[0] == wd && s[1] == ht;
                }
                assertTrue(where + " is " + wd + " x " + ht + ", not Hero, Wide, Tile or Panel", known);
                if (ht == ROWS) {
                    heroes++;
                    assertEquals(where + ": the hero is on the left", 0, num(w, "x"));
                }
            }
            assertTrue(tab.get("name") + ": at most one hero", heroes <= 1);
        }
    }

    @Test
    public void tabNamesMatchTheCodeAndEachAutoModeIsUsedOnce() throws IOException {
        Set<String> names = new HashSet<>();
        Map<String, Integer> modes = new HashMap<>();
        for (Map<String, Object> tab : tabs()) {
            assertTrue("one tab per name: " + tab.get("name"), names.add((String) tab.get("name")));
            String mode = (String) tab.get("mode");
            if (mode != null && !"none".equals(mode)) {
                modes.merge(mode, 1, Integer::sum);
            }
        }
        for (String t : new String[] {DashboardHooks.TAB_ROUTE, DashboardHooks.TAB_AUTO, DashboardHooks.TAB_FLYWHEEL, "Shot table", DashboardHooks.TAB_VISION,
                DashboardHooks.TAB_DRIVE, DashboardHooks.TAB_HEALTH}) {
            assertTrue("layout has the tab " + t, names.contains(t));
        }
        for (String m : new String[] {"disabled", "auto", "teleop", "testing"}) {
            assertEquals("tabs that open for " + m, Integer.valueOf(1), modes.get(m));
        }
    }

    @Test
    @SuppressWarnings("unchecked")
    public void everyTopicACardReadsIsSentByOurCodeOrKinetic() throws IOException {
        StringBuilder src = new StringBuilder();
        collect(file("src/main/java"), src);
        String code = src.toString();
        List<String> missing = new ArrayList<>();
        int checked = 0;
        for (Map<String, Object> tab : tabs()) {
            for (Map<String, Object> w : widgets(tab)) {
                List<String> topics = new ArrayList<>();
                Map<String, Object> c = (Map<String, Object>) w.get("config");
                for (String k : TOPIC_KEYS) {
                    if (c.get(k) instanceof String) {
                        topics.add((String) c.get(k));
                    }
                }
                for (String list : new String[] {"series", "items"}) {
                    if (c.get(list) instanceof List) {
                        for (Object o : (List<Object>) c.get(list)) {
                            topics.add((String) ((Map<String, Object>) o).get("topic"));
                        }
                    }
                }
                if (c.get("topics") instanceof List) {
                    for (Object o : (List<Object>) c.get("topics")) {
                        topics.add((String) o);
                    }
                }
                for (String t : topics) {
                    if (t == null || t.isEmpty()) {
                        continue;   // found by role
                    }
                    checked++;
                    // the full name, or "Group/leaf" built as a group plus a quoted leaf
                    String leaf = t.substring(t.lastIndexOf('/') + 1);
                    String group = t.substring(0, Math.max(0, t.indexOf('/')));
                    if (!code.contains("\"" + t + "\"") && !(code.contains("\"" + leaf + "\"") && code.contains("\"" + group))) {
                        missing.add(tab.get("name") + "/" + w.get("id") + ": " + t);
                    }
                }
            }
        }
        assertTrue("topics checked: " + checked, checked > 40);
        assertFalse("cards read topics nobody sends: " + missing, !missing.isEmpty());
    }

    private static void collect(File dir, StringBuilder out) throws IOException {
        File[] files = dir.listFiles();
        if (files == null) {
            return;
        }
        for (File f : files) {
            if (f.isDirectory()) {
                collect(f, out);
            } else if (f.getName().endsWith(".java")) {
                out.append(read(f)).append('\n');
            }
        }
    }
}
