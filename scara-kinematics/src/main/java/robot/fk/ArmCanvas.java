package robot.fk;

import javafx.geometry.VPos;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.layout.Pane;
import javafx.scene.paint.Color;
import javafx.scene.shape.ArcType;
import javafx.scene.shape.StrokeLineCap;
import javafx.scene.text.Font;
import javafx.scene.text.TextAlignment;
import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.util.ArrayList;
import java.util.List;

/**
 * Draws the arm pose on a resizable canvas, like a plot on drafting paper.
 * All positions come from RobotArm2D (homogeneous matrices); this class only converts
 * world units to pixels and draws.
 */
public class ArmCanvas extends Pane {

    // Palette (kept in sync with styles.css)
    static final Color PAPER = Color.web("#F3F5F2");
    static final Color GRID = Color.web("#DCE3E0");
    static final Color GRID_MAJOR = Color.web("#C3CEC9");
    static final Color INK = Color.web("#2B333B");
    static final Color MUTED = Color.web("#56616A");
    static final Color LINK_ONE = Color.web("#33658A");
    static final Color LINK_TWO = Color.web("#B7791F");
    static final Color TRACE = Color.web("#A23B3B");

    private final Canvas canvas = new Canvas();

    private RobotArm2D arm;
    private double q1;
    private double q2;
    private final List<Vec2> trace = new ArrayList<>();
    private Vec2 target;            // optional goal marker (used by the IK app)
    private boolean showLabels = true;

    public ArmCanvas(RobotArm2D arm) {
        this.arm = arm;
        getChildren().add(canvas);
        getStyleClass().add("arm-canvas");
        widthProperty().addListener((o, a, b) -> redraw());
        heightProperty().addListener((o, a, b) -> redraw());
    }

    @Override
    protected void layoutChildren() {
        canvas.setWidth(getWidth());
        canvas.setHeight(getHeight());
        redraw();
    }

    public void setArm(RobotArm2D arm) {
        this.arm = arm;
        redraw();
    }

    public void setPose(double q1Deg, double q2Deg) {
        this.q1 = q1Deg;
        this.q2 = q2Deg;
        redraw();
    }

    /** Marks a goal point (Part B). Pass null to remove it. */
    public void setTarget(Vec2 target) {
        this.target = target;
        redraw();
    }

    /** The coordinate read-outs next to the joints can be hidden when the side panel already shows them. */
    public void setShowLabels(boolean show) {
        this.showLabels = show;
        redraw();
    }

    public void clearTrace() {
        trace.clear();
        redraw();
    }

    public void addTracePoint(Vec2 p) {
        trace.add(p);
    }

    // ---------- coordinate conversion ----------

    private double scale() {
        double extent = arm.maxReach() * 1.18;
        return Math.min(getWidth(), getHeight()) / (2 * extent);
    }

    private double toPxX(double x) { return getWidth() / 2 + x * scale(); }
    private double toPxY(double y) { return getHeight() / 2 - y * scale(); } // screen y points down

    // ---------- drawing ----------

    public void redraw() {
        double w = getWidth();
        double h = getHeight();
        if (w <= 0 || h <= 0 || arm == null) return;

        GraphicsContext g = canvas.getGraphicsContext2D();
        g.setFill(PAPER);
        g.fillRect(0, 0, w, h);

        drawGrid(g, w, h);
        drawReach(g);
        drawTrace(g);
        drawTarget(g);
        drawArm(g);
    }

    private void drawTarget(GraphicsContext g) {
        if (target == null) return;
        double x = toPxX(target.x()), y = toPxY(target.y());
        g.setStroke(INK);
        g.setLineWidth(1.75);
        g.strokeLine(x - 9, y - 9, x + 9, y + 9);
        g.strokeLine(x - 9, y + 9, x + 9, y - 9);
        g.setFont(Font.font(12));
        g.setFill(INK);
        g.setTextAlign(TextAlignment.LEFT);
        g.setTextBaseline(VPos.TOP);
        g.fillText("Target " + target, x + 12, y + 8);
    }

    private void drawGrid(GraphicsContext g, double w, double h) {
        double step = niceStep(arm.maxReach() * 1.18 * 2 / 12);
        double s = scale();
        double halfW = w / 2 / s;
        double halfH = h / 2 / s;

        g.setLineWidth(1);
        g.setFont(Font.font(11));
        g.setFill(MUTED);

        int nx = (int) Math.ceil(halfW / step);
        for (int i = -nx; i <= nx; i++) {
            double px = Math.round(toPxX(i * step)) + 0.5;
            g.setStroke(i % 5 == 0 ? GRID_MAJOR : GRID);
            g.strokeLine(px, 0, px, h);
            if (i != 0) {
                g.setTextAlign(TextAlignment.CENTER);
                g.setTextBaseline(VPos.TOP);
                g.fillText(fmt(i * step), px, toPxY(0) + 4);
            }
        }
        int ny = (int) Math.ceil(halfH / step);
        for (int j = -ny; j <= ny; j++) {
            double py = Math.round(toPxY(j * step)) + 0.5;
            g.setStroke(j % 5 == 0 ? GRID_MAJOR : GRID);
            g.strokeLine(0, py, w, py);
            if (j != 0) {
                g.setTextAlign(TextAlignment.RIGHT);
                g.setTextBaseline(VPos.CENTER);
                g.fillText(fmt(j * step), toPxX(0) - 5, py);
            }
        }

        // x and y axes
        g.setStroke(INK.deriveColor(0, 1, 1, 0.55));
        g.setLineWidth(1.25);
        g.strokeLine(0, toPxY(0), w, toPxY(0));
        g.strokeLine(toPxX(0), 0, toPxX(0), h);
        g.setFill(INK);
        g.setTextAlign(TextAlignment.RIGHT);
        g.setTextBaseline(VPos.BOTTOM);
        g.fillText("x", w - 8, toPxY(0) - 4);
        g.setTextAlign(TextAlignment.LEFT);
        g.setTextBaseline(VPos.TOP);
        g.fillText("y", toPxX(0) + 6, 6);
    }

    private void drawReach(GraphicsContext g) {
        double s = scale();
        g.setStroke(MUTED.deriveColor(0, 1, 1, 0.6));
        g.setLineWidth(1);
        g.setLineDashes(4, 5);
        double rMax = arm.maxReach() * s;
        g.strokeOval(toPxX(0) - rMax, toPxY(0) - rMax, rMax * 2, rMax * 2);
        double rMin = arm.minReach() * s;
        if (rMin > 1) {
            g.strokeOval(toPxX(0) - rMin, toPxY(0) - rMin, rMin * 2, rMin * 2);
        }
        g.setLineDashes((double[]) null);
    }

    private void drawTrace(GraphicsContext g) {
        if (trace.size() < 2) return;
        g.setStroke(TRACE.deriveColor(0, 1, 1, 0.7));
        g.setLineWidth(2);
        g.setLineDashes(2, 4);
        g.beginPath();
        g.moveTo(toPxX(trace.get(0).x()), toPxY(trace.get(0).y()));
        for (int i = 1; i < trace.size(); i++) {
            g.lineTo(toPxX(trace.get(i).x()), toPxY(trace.get(i).y()));
        }
        g.stroke();
        g.setLineDashes((double[]) null);
    }

    private void drawArm(GraphicsContext g) {
        Vec2 j1 = Vec2.ORIGIN;
        Vec2 j2 = arm.jointTwo(q1);
        Vec2 ee = arm.endEffector(q1, q2);

        double x0 = toPxX(j1.x()), y0 = toPxY(j1.y());
        double x1 = toPxX(j2.x()), y1 = toPxY(j2.y());
        double x2 = toPxX(ee.x()), y2 = toPxY(ee.y());

        // Fixed base under joint 1, with hatching to read as "fixed to ground"
        g.setFill(INK);
        g.fillRect(x0 - 22, y0 + 14, 44, 5);
        g.setStroke(INK);
        g.setLineWidth(1);
        for (int i = -20; i <= 18; i += 6) {
            g.strokeLine(x0 + i, y0 + 19, x0 + i - 6, y0 + 27);
        }
        g.setStroke(INK);
        g.setLineWidth(2);
        g.strokeLine(x0 - 10, y0 + 14, x0, y0);
        g.strokeLine(x0 + 10, y0 + 14, x0, y0);

        drawAngleArcs(g, x0, y0, x1, y1);

        // Links
        g.setLineCap(StrokeLineCap.ROUND);
        g.setStroke(LINK_ONE);
        g.setLineWidth(12);
        g.strokeLine(x0, y0, x1, y1);
        g.setStroke(LINK_TWO);
        g.setLineWidth(9);
        g.strokeLine(x1, y1, x2, y2);
        g.setLineCap(StrokeLineCap.SQUARE);

        // Joints
        drawJoint(g, x0, y0, 9);
        drawJoint(g, x1, y1, 8);

        // End-effector: open ring with cross hairs
        g.setStroke(TRACE);
        g.setLineWidth(2);
        g.strokeOval(x2 - 8, y2 - 8, 16, 16);
        g.strokeLine(x2 - 13, y2, x2 - 4, y2);
        g.strokeLine(x2 + 4, y2, x2 + 13, y2);
        g.strokeLine(x2, y2 - 13, x2, y2 - 4);
        g.strokeLine(x2, y2 + 4, x2, y2 + 13);

        if (!showLabels) return;

        // Labels
        g.setFont(Font.font(12));
        g.setFill(INK);
        g.setTextBaseline(VPos.BOTTOM);
        g.setTextAlign(TextAlignment.LEFT);
        g.fillText("Joint 2 " + j2, x1 + 12, y1 - 8);
        g.setFill(TRACE);
        g.fillText("End-effector " + ee, x2 + 14, y2 - 10);
    }

    private void drawAngleArcs(GraphicsContext g, double x0, double y0, double x1, double y1) {
        g.setLineWidth(1.25);
        g.setFont(Font.font(12));
        g.setTextAlign(TextAlignment.CENTER);
        g.setTextBaseline(VPos.CENTER);

        // q1: measured from the world x-axis
        double r1 = 34;
        g.setStroke(LINK_ONE);
        g.strokeArc(x0 - r1, y0 - r1, r1 * 2, r1 * 2, 0, q1, ArcType.OPEN);
        double mid1 = Math.toRadians(q1 / 2);
        g.setFill(LINK_ONE);
        g.fillText("q1", x0 + (r1 + 12) * Math.cos(mid1), y0 - (r1 + 12) * Math.sin(mid1));

        // q2: measured from the extension of link 1
        double r2 = 28;
        g.setStroke(LINK_TWO);
        g.setLineDashes(3, 3);
        double ext = 46;
        g.strokeLine(x1, y1, x1 + ext * Math.cos(Math.toRadians(q1)), y1 - ext * Math.sin(Math.toRadians(q1)));
        g.setLineDashes((double[]) null);
        g.strokeArc(x1 - r2, y1 - r2, r2 * 2, r2 * 2, q1, q2, ArcType.OPEN);
        double mid2 = Math.toRadians(q1 + q2 / 2);
        g.setFill(LINK_TWO);
        g.fillText("q2", x1 + (r2 + 12) * Math.cos(mid2), y1 - (r2 + 12) * Math.sin(mid2));
    }

    private void drawJoint(GraphicsContext g, double x, double y, double r) {
        g.setFill(PAPER);
        g.fillOval(x - r, y - r, r * 2, r * 2);
        g.setStroke(INK);
        g.setLineWidth(2.5);
        g.strokeOval(x - r, y - r, r * 2, r * 2);
        g.setFill(INK);
        g.fillOval(x - 2.5, y - 2.5, 5, 5);
    }

    /** Rounds a raw grid step to 1, 2 or 5 x 10^n. */
    private static double niceStep(double raw) {
        double pow = Math.pow(10, Math.floor(Math.log10(raw)));
        double n = raw / pow;
        double nice = n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10;
        return nice * pow;
    }

    private static String fmt(double v) {
        return (Math.abs(v - Math.rint(v)) < 1e-9) ? String.valueOf((long) Math.rint(v)) : String.format("%.1f", v);
    }
}
