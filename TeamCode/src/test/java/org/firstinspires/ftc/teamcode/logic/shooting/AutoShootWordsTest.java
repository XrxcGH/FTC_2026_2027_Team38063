package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Test;

/**
 * The auto-score "Waiting:" and "Stopped:" lines show plain words, not code names, and README.md "Waiting and Stopped" (the booklet's
 * Driver Station Messages table) lists every line BioBuzzRobot can show.
 */
public class AutoShootWordsTest {
    /** Most characters of words after "Waiting: " or "Stopped: ", so the line fits the Driver Hub screen. */
    private static final int MAX_WORDS_CHARS = 28;

    /** Never shown in TeleOp: BioBuzzRobot feeds until RT is let go, so the shot limit and the feed time limits are AUTO only. */
    private static final List<Enum<?>> AUTO_ONLY = Arrays.<Enum<?>>asList(AutoShootController.Refusal.VOLLEY_COMPLETE,
            AutoShootController.Fault.SPINUP_TIMEOUT, AutoShootController.Fault.FEED_TIMEOUT);

    /** Situation: every refusal and fault. Expected: plain words (not the code name), 1 to 28 characters. */
    @Test
    public void everyReasonHasShortPlainWords() {
        for (AutoShootController.Refusal r : AutoShootController.Refusal.values()) {
            if (r != AutoShootController.Refusal.NONE) {
                checkWords(r.name(), r.words);
            }
        }
        for (AutoShootController.Fault f : AutoShootController.Fault.values()) {
            if (f != AutoShootController.Fault.NONE) {
                checkWords(f.name(), f.words);
            }
        }
    }

    /** Situation: README.md "Waiting and Stopped". Expected: its first column lists every TeleOp line, no old words, and names no code. */
    @Test
    public void theReadmeTableListsEveryLineBioBuzzRobotShows() throws IOException {
        String firstColumn = firstColumn(read("README.md"));
        for (AutoShootController.Refusal r : AutoShootController.Refusal.values()) {
            if (r != AutoShootController.Refusal.NONE && !AUTO_ONLY.contains(r)) {
                String line = "`Waiting: " + r.words + "`";
                assertTrue("README.md Waiting and Stopped must list " + line, firstColumn.contains(line));
            }
        }
        for (AutoShootController.Fault f : AutoShootController.Fault.values()) {
            if (f != AutoShootController.Fault.NONE && !AUTO_ONLY.contains(f)) {
                String line = "`Stopped: " + f.words + "`";
                assertTrue("README.md Waiting and Stopped must list " + line, firstColumn.contains(line));
            }
        }
        assertTrue("the shot-limit note", firstColumn.contains("`4 counted: let go when empty`"));
        for (Enum<?> e : allReasons()) {
            assertFalse("the words column shows the code name " + e.name(), firstColumn.contains(e.name()));
        }
        // and no old words: each `Waiting: ...` / `Stopped: ...` in the table is words the code can still show
        Matcher m = Pattern.compile("`(Waiting|Stopped): ([^`]*)`").matcher(firstColumn);
        while (m.find()) {
            boolean known = false;
            for (AutoShootController.Refusal r : AutoShootController.Refusal.values()) {
                known |= m.group(1).equals("Waiting") && r != AutoShootController.Refusal.NONE && r.words.equals(m.group(2));
            }
            for (AutoShootController.Fault f : AutoShootController.Fault.values()) {
                known |= m.group(1).equals("Stopped") && f != AutoShootController.Fault.NONE && f.words.equals(m.group(2));
            }
            assertTrue("README.md lists words the code never shows: " + m.group(), known);
        }
    }

    private static void checkWords(String name, String words) {
        assertFalse(name + " has no words", words.isEmpty());
        assertTrue(name + " words longer than " + MAX_WORDS_CHARS + ": " + words, words.length() <= MAX_WORDS_CHARS);
        assertFalse(name + " words are the code name", words.contains("_"));
    }

    private static List<Enum<?>> allReasons() {
        List<Enum<?>> all = new ArrayList<Enum<?>>();
        all.addAll(Arrays.asList(AutoShootController.Refusal.values()));
        all.addAll(Arrays.asList(AutoShootController.Fault.values()));
        all.remove(AutoShootController.Refusal.NONE);
        all.remove(AutoShootController.Fault.NONE);
        return all;
    }

    /** The first column of each table row under "### Waiting and Stopped" (up to the next heading), one row per line. */
    private static String firstColumn(String readme) {
        String[] lines = readme.replace("\r\n", "\n").split("\n");
        StringBuilder sb = new StringBuilder();
        boolean in = false;
        for (String line : lines) {
            if (line.startsWith("#")) {
                in = line.trim().equals("### Waiting and Stopped");
                continue;
            }
            String[] c = line.split("\\|");
            if (in && line.startsWith("|") && c.length >= 4) {
                sb.append(c[1].trim()).append('\n');
            }
        }
        assertTrue("README.md has no Waiting and Stopped table", sb.length() > 0);
        return sb.toString();
    }

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    private static String read(String relativeToRepoRoot) throws IOException {
        File a = new File("../" + relativeToRepoRoot);
        File b = new File(relativeToRepoRoot);
        File use = a.exists() ? a : b;
        if (!use.exists()) {
            throw new AssertionError("Cannot find " + relativeToRepoRoot + " from " + new File(".").getAbsolutePath());
        }
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8);
    }
}
