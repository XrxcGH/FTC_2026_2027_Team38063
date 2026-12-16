package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import javax.xml.parsers.DocumentBuilderFactory;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

/**
 * Tests what a student reads off the diagrams: the partner route's target cell is not drawn as a plain DOWN cell
 * (the picture is the match start); the page shows diagrams large enough to read their labels.
 */
public class DiagramReadabilityTest {
    private static Document parse(String xml) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(xml.getBytes(StandardCharsets.UTF_8)));
    }

    /** Every {@code text.cell-cue} with the cell (alliance, side) it sits in. */
    private static List<String> cues(String svg) throws Exception {
        List<String> out = new ArrayList<String>();
        NodeList groups = parse(svg).getElementsByTagName("g");
        for (int i = 0; i < groups.getLength(); i++) {
            Element g = (Element) groups.item(i);
            if (!"cell cell-down".equals(g.getAttribute("class"))) {
                continue;
            }
            NodeList texts = g.getElementsByTagName("text");
            for (int k = 0; k < texts.getLength(); k++) {
                Element t = (Element) texts.item(k);
                if ("cell-cue".equals(t.getAttribute("class"))) {
                    out.add(g.getAttribute("data-alliance") + " " + g.getAttribute("data-side") + ": " + t.getTextContent());
                }
            }
        }
        return out;
    }

    /**
     * Situation: the partner route, whose volley goes into the cell that is DOWN at match start and comes up with the partner's tip.
     * Expected: that cell (REAR of the red HIVE, AUDIENCE of the blue) says "UP after the tip" under its DOWN label; no other cell does.
     */
    @Test
    public void theCellThatComesUpWithThePartnersTipSaysSo() throws Exception {
        AutoRoute partner = RemovedRoutes.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        assertEquals("[RED REAR: UP after the tip]", cues(RouteSvgRenderer.renderDebug(partner, Alliance.RED)).toString());
        assertEquals("[BLUE AUDIENCE: UP after the tip]", cues(RouteSvgRenderer.renderDebug(partner, Alliance.BLUE)).toString());
    }

    /** Situation: a route that shoots only at the cell that is UP from the start. Expected: no cue (nothing to explain). */
    @Test
    public void aRouteThatShootsAtTheCellThatIsUpFromTheStartHasNoCue() throws Exception {
        for (Alliance a : Alliance.values()) {
            assertTrue(cues(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("wall_shoot_park"), a)).isEmpty());
            assertTrue(cues(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("self_garden3_no_park"), a)).isEmpty());
        }
    }

    /**
     * Situation: the gallery page.
     * Expected: a route's two diagrams sit one under the other (so 9 px labels stay readable); the full-size link stays.
     */
    @Test
    public void thePageShowsOneDiagramPerRow() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertTrue(html.contains(".pair { display: grid; grid-template-columns: minmax(0, 1fr);"));
        assertFalse(html.contains("repeat(2, minmax(0, 1fr))"));
        assertTrue(html.contains("<a href=\"" + RouteGallery.svgFileName(RouteCatalog.menuNumber("red_leave_park"), RouteCatalog.byId("red_leave_park"), Alliance.RED) + "\"><img class=\"diagram\""));
    }
}
