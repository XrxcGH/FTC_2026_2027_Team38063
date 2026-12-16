package org.firstinspires.ftc.teamcode.logic.routes;

/** One finding of the {@link RouteValidator}. ERROR = the route cannot work or breaks a rule. WARN = check it on the field. */
public final class Issue {

    public enum Severity {
        ERROR,
        WARN
    }

    /** The rule behind a finding, with its BIOBUZZ manual (TU12, 2026-12-05) number. */
    public enum Rule {
        /** G304: a legal start placement. */
        START_G304("G304", "legal start placement"),
        /** 9.2: the robot stays on the field (the wall is solid). */
        FIELD_BOUNDS("9.2", "stay inside the field"),
        /** G417 and G409: keep clear of the HIVE frame. */
        HIVE_KEEPOUT("G417/G409", "keep out of the HIVE frame"),
        /**
         * G304.D: no FLOWER contact at the start. During legs the keep-out is our own safety margin: G418 allows touching a FLOWER
         * while taking POLLEN, but never knock POLLEN out the side or push NECTAR out (G418.D/F).
         */
        FLOWER_KEEPOUT("G304.D/G418", "keep out of FLOWER plates"),
        /** 9.7 and G418.B: POLLEN only come out of the bottom; the shovel goes under the FLOWER and they roll into the intake. */
        FLOWER_COLLECT("9.7/G418.B", "collect the FLOWER's POLLEN with the shovel"),
        /** G402 (AUTO opponent interference): in AUTO the whole robot stays on its own side (columns A-C red, D-F blue). */
        SIDE_G402("G402", "stay on the own side in AUTO"),
        /** G407: at most 4 SCORING ELEMENTS (POLLEN + NECTAR) under control; our robot only takes POLLEN, so this is 4 POLLEN. */
        CAPACITY_G407("G407", "at most 4 POLLEN held"),
        /** 10.3.1 and G402: where POLLEN can be taken from in AUTO. */
        SOURCE("10.3.1/G402", "POLLEN sources"),
        /** 10.1 and 10.4: AUTO lasts 30 s. (G401 is "no driver input in AUTO"; the old name stays.) */
        TIME_G401("10.1/10.4", "finish within the 30 s AUTO"),
        /** Design rule: do not end AUTO inside the HIVE frame box (no manual rule bans it; G417 if the robot touches the HIVE). */
        END_POSE("-", "end pose outside the HIVE frame box"),
        /** G417: shoot into an UP cell from the standoff band. */
        SHOOT_POSE("G417", "shooting pose"),
        /** G417: only an upward-facing cell may be launched into. */
        SHOOT_TARGET("G417", "shoot at an UP cell"),
        /** 10.5.4: PARK means partly inside the own LOADING ZONE. */
        PARK_ZONE("10.5.4", "PARK inside the LOADING ZONE"),
        /** 10.5.4 and QA21: LEAVE is judged at the end of AUTO; touching any perimeter wall (also in the LOADING ZONE) loses it. */
        LEAVE_QA21("10.5.4/QA21", "LEAVE needs the robot off every wall at the end"),
        /** G409: do not catch or deflect what a tipped HIVE releases before it touches the floor. */
        SPILL_G409("G409", "stay out of where a tipped cell's POLLEN and NECTAR fall"),
        /** Design rule: the route must match who shoots the first tip. */
        TIP_ASSUMPTION("-", "first-tip assumption"),
        /** QA46: a cell with NECTAR may need one more POLLEN, so plan one more than the minimum there (not for an empty cell). */
        TIP_MARGIN("QA46", "plan a spare POLLEN for a cell that holds NECTAR"),
        /** Design rule: an explicit pose should be where the route already is. */
        IMPLICIT_MOVE("-", "pose reached by an unplanned move"),
        /** Design rule: a leg must be a path the robot can follow; its heading may not jump. */
        PATH_SHAPE("-", "a path the robot can follow");

        private final String manualRule;
        private final String title;

        Rule(String manualRule, String title) {
            this.manualRule = manualRule;
            this.title = title;
        }

        /** The manual rule number(s), e.g. "G402"; "-" for a design rule. */
        public String manualRule() {
            return manualRule;
        }

        public String title() {
            return title;
        }
    }

    public final Severity severity;
    /** Step index (0-based), or -1 for the whole route. */
    public final int stepIndex;
    public final Rule rule;
    public final String message;

    public Issue(Severity severity, int stepIndex, Rule rule, String message) {
        this.severity = severity;
        this.stepIndex = stepIndex;
        this.rule = rule;
        this.message = message;
    }

    public boolean isError() {
        return severity == Severity.ERROR;
    }

    /** Step number as in the diagram: 1-based, 0 for the whole route. */
    public int stepNumber() {
        return stepIndex + 1;
    }

    @Override
    public String toString() {
        String where = stepIndex < 0 ? "route" : "step " + stepNumber();
        return severity + " " + where + " [" + rule.manualRule() + "] " + message;
    }
}
