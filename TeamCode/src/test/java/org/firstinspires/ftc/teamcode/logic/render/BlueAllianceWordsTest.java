package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;

import javax.xml.parsers.DocumentBuilderFactory;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

/**
 * Checks that the words on a BLUE diagram and on the gallery page describe the BLUE route (the RED route turned half a turn).
 * The start tile and every wall or side word change with it: RED B1 is BLUE E6.
 */
public class BlueAllianceWordsTest {
    private static Document parse(String xml) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(xml.getBytes(StandardCharsets.UTF_8)));
    }

    private static List<Element> all(Document d, String tag) {
        List<Element> out = new ArrayList<Element>();
        NodeList nl = d.getElementsByTagName(tag);
        for (int i = 0; i < nl.getLength(); i++) {
            out.add((Element) nl.item(i));
        }
        return out;
    }

    private static Element byId(Document d, String id) {
        for (Element e : all(d, "*")) {
            if (id.equals(e.getAttribute("id"))) {
                return e;
            }
        }
        throw new AssertionError("no element with id " + id);
    }

    private static String tileOf(AutoRoute r) {
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /**
     * Situation: every route of the catalog, in both frames.
     * Expected: the tile name of the route is the tile its own start pose is in (RED B1 is BLUE E6, C1 is D6, A4 is F3, B6 is E1).
     */
    @Test
    public void everyRoutesStartTileIsTheTileOfItsStartPoseInBothFrames() {
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                assertEquals(red.id() + " " + a, tileOf(r), r.startTile());
            }
        }
        assertEquals("E6", RemovedRoutes.byId("red_b1").forAlliance(Alliance.BLUE).startTile());
        assertEquals("D6", RemovedRoutes.byId("red_c1").forAlliance(Alliance.BLUE).startTile());
        assertEquals("F3", RouteCatalog.byId("red_leave_park").forAlliance(Alliance.BLUE).startTile());
        assertEquals("E1", RouteCatalog.byId("partner_b6_red_flower_tip_park").forAlliance(Alliance.BLUE).startTile());
    }

    /**
     * Situation: the BLUE diagram of a route that starts in tile B1 for RED.
     * Expected: its subtitle, START label and screen-reader description name tile E6 and never B1.
     */
    @Test
    public void theBlueDiagramNamesTheBlueTile() throws Exception {
        Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE_B1), Alliance.BLUE));
        String subtitle = byId(d, "subtitle").getTextContent();
        assertTrue(subtitle, subtitle.contains("start tile E6"));
        assertFalse(subtitle, subtitle.contains("B1"));
        String desc = byId(d, "svg-desc").getTextContent();
        assertTrue(desc, desc.contains("starting in tile E6"));
        assertFalse(desc, desc.contains("B1"));
        boolean start = false;
        for (Element t : all(d, "text")) {
            if ("step-label".equals(t.getAttribute("class")) && t.getTextContent().startsWith("START ")) {
                assertEquals("START E6", t.getTextContent());
                start = true;
            }
        }
        assertTrue("a START label", start);
        // and the RED diagram still says B1
        String redSubtitle = byId(parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE_B1), Alliance.RED)), "subtitle").getTextContent();
        assertTrue(redSubtitle, redSubtitle.contains("start tile B1"));
    }

    /**
     * Situation: the catalog titles, which both diagrams of a route print.
     * Expected: none names a tile, "Red", left or right, or a wall that changes for BLUE (it would be wrong on the BLUE picture).
     */
    @Test
    public void noTitleUsesWordsThatAreOnlyTrueForRed() {
        Pattern tile = Pattern.compile("\\b[A-F][1-6]\\b");
        for (AutoRoute r : RouteCatalog.all()) {
            String t = r.title();
            assertFalse(r.id() + ": " + t, tile.matcher(t).find());
            for (String word : new String[] {"Red ", "red ", "left", "right", "rear", "audience", "Audience"}) {
                assertFalse(r.id() + " says '" + word + "': " + t, t.contains(word));
            }
        }
    }

    /**
     * Situation: the notes of a step, which are written in RED words.
     * Expected: the RED diagram's tooltip carries the note; the BLUE one does not (it would describe the other half of the field).
     */
    @Test
    public void theBlueTooltipsLeaveOutTheRedWordsOfTheNotes() {
        AutoRoute route = RouteCatalog.byId("partner_b6_red_flower_tip_park");
        String note = route.step(0).note();
        assertFalse(note.isEmpty());
        assertTrue(RouteSvgRenderer.renderDebug(route, Alliance.RED).contains(SvgWriter.esc(note)));
        assertFalse(RouteSvgRenderer.renderDebug(route, Alliance.BLUE).contains(SvgWriter.esc(note)));
    }

    /**
     * Situation: the gallery page.
     * Expected: each route names both tiles and has a key to read its words as BLUE; no line says a blue robot always starts at the top.
     */
    @Test
    public void theGalleryNamesBothTilesAndSaysHowToReadTheRedWordsForBlue() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertFalse("a blue robot does not always start at the top", html.contains("so a blue robot starts at the top"));
        assertTrue(html.contains("a RED start on the audience wall (the bottom of the picture) becomes a BLUE start on the rear wall"));
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute blue = red.forAlliance(Alliance.BLUE);
            assertTrue(red.id(), html.contains("<td>RED " + tileOf(red) + ", BLUE " + tileOf(blue) + "</td>"));
            assertTrue(red.id(), html.contains("start tile " + tileOf(red) + " is " + tileOf(blue) + " for BLUE"));
        }
        assertEquals("one key per route", RouteCatalog.all().size(), html.split("class=\"readingkey", -1).length - 1);
    }
}
