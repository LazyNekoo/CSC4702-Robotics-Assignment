package robot.ik;

import javafx.geometry.VPos;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.layout.Pane;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.scene.text.TextAlignment;
import robot.ga.GenerationResult;

import java.math.BigDecimal;
import java.util.List;

/**
 * Best error of each generation on a log scale, with the 0.01 pass line.
 * One series, so it is labelled directly instead of with a legend.
 */
public class ConvergenceChart extends Pane {

    private static final Color PAPER = Color.web("#F3F5F2");
    private static final Color RULE = Color.web("#C3CEC9");
    private static final Color INK = Color.web("#2B333B");
    private static final Color MUTED = Color.web("#56616A");
    private static final Color STEEL = Color.web("#33658A");
    private static final Color SIGNAL = Color.web("#A23B3B");
    private static final double PASS_LIMIT = 0.01;
    private static final double FLOOR = 1e-6; // an error of exactly 0 cannot be drawn on a log axis

    private final Canvas canvas = new Canvas();
    private List<GenerationResult> data = List.of();
    private int shown = 0;

    public ConvergenceChart() {
        getChildren().add(canvas);
        setMinHeight(150);
        setPrefHeight(190);
    }

    public void setData(List<GenerationResult> data) {
        this.data = data;
        this.shown = 0;
        redraw();
    }

    /** Highlights the generation currently on screen. */
    public void setShown(int generation) {
        this.shown = generation;
        redraw();
    }

    @Override
    protected void layoutChildren() {
        canvas.setWidth(getWidth());
        canvas.setHeight(getHeight());
        redraw();
    }

    private void redraw() {
        double w = getWidth(), h = getHeight();
        if (w <= 0 || h <= 0) return;
        GraphicsContext g = canvas.getGraphicsContext2D();
        g.setFill(PAPER);
        g.fillRect(0, 0, w, h);
        g.setFont(Font.font(11));

        double left = 56, right = 20, top = 22, bottom = 30;
        double pw = w - left - right, ph = h - top - bottom;

        g.setFill(INK);
        g.setTextAlign(TextAlignment.LEFT);
        g.setTextBaseline(VPos.TOP);
        g.fillText("Error of the best chromosome per generation (log scale)", left, 4);

        if (data.isEmpty() || pw <= 10 || ph <= 10) {
            g.setFill(MUTED);
            g.setTextAlign(TextAlignment.CENTER);
            g.setTextBaseline(VPos.CENTER);
            g.fillText("Solve a target to see the error fall.", left + pw / 2, top + ph / 2);
            return;
        }

        double maxErr = FLOOR, minErr = Double.MAX_VALUE;
        for (GenerationResult r : data) {
            double e = Math.max(FLOOR, r.error());
            maxErr = Math.max(maxErr, e);
            minErr = Math.min(minErr, e);
        }
        int hiExp = (int) Math.ceil(Math.log10(Math.max(maxErr, PASS_LIMIT)));
        int loExp = (int) Math.floor(Math.log10(Math.min(minErr, 1e-3)));
        if (hiExp <= loExp) hiExp = loExp + 1;

        // decade gridlines + labels
        g.setLineWidth(1);
        for (int e = loExp; e <= hiExp; e++) {
            double y = yFor(Math.pow(10, e), loExp, hiExp, top, ph);
            g.setStroke(RULE);
            g.strokeLine(left, Math.round(y) + 0.5, left + pw, Math.round(y) + 0.5);
            g.setFill(MUTED);
            g.setTextAlign(TextAlignment.RIGHT);
            g.setTextBaseline(VPos.CENTER);
            g.fillText(plain(Math.pow(10, e)), left - 6, y);
        }

        int lastGen = data.get(data.size() - 1).generation();
        double xScale = pw / Math.max(1, lastGen);

        // pass line
        double yPass = yFor(PASS_LIMIT, loExp, hiExp, top, ph);
        g.setStroke(SIGNAL);
        g.setLineWidth(1.5);
        g.setLineDashes(5, 4);
        g.strokeLine(left, yPass, left + pw, yPass);
        g.setLineDashes((double[]) null);
        g.setFill(SIGNAL);
        g.setTextAlign(TextAlignment.RIGHT);
        g.setTextBaseline(VPos.BOTTOM);
        g.fillText("0.01 pass line", left + pw, yPass - 3);

        // series
        g.setStroke(STEEL);
        g.setLineWidth(2);
        g.beginPath();
        for (int i = 0; i < data.size(); i++) {
            GenerationResult r = data.get(i);
            double x = left + r.generation() * xScale;
            double y = yFor(Math.max(FLOOR, r.error()), loExp, hiExp, top, ph);
            if (i == 0) g.moveTo(x, y); else g.lineTo(x, y);
        }
        g.stroke();

        // current generation
        int idx = Math.max(0, Math.min(shown, data.size() - 1));
        GenerationResult cur = data.get(idx);
        double cx = left + cur.generation() * xScale;
        double cy = yFor(Math.max(FLOOR, cur.error()), loExp, hiExp, top, ph);
        g.setStroke(INK);
        g.setLineWidth(1);
        g.strokeLine(Math.round(cx) + 0.5, top, Math.round(cx) + 0.5, top + ph);
        g.setFill(PAPER);
        g.fillOval(cx - 5, cy - 5, 10, 10);
        g.setStroke(INK);
        g.setLineWidth(2);
        g.strokeOval(cx - 5, cy - 5, 10, 10);

        // x axis
        g.setFill(MUTED);
        g.setTextBaseline(VPos.TOP);
        g.setTextAlign(TextAlignment.LEFT);
        g.fillText("0", left, top + ph + 6);
        g.setTextAlign(TextAlignment.RIGHT);
        g.fillText(lastGen + "", left + pw, top + ph + 6);
        g.setTextAlign(TextAlignment.CENTER);
        g.fillText("generation", left + pw / 2, top + ph + 6);
    }

    private static double yFor(double value, int loExp, int hiExp, double top, double ph) {
        double t = (Math.log10(value) - loExp) / (hiExp - loExp);
        return top + ph * (1 - t);
    }

    private static String plain(double v) {
        return new BigDecimal(v).round(new java.math.MathContext(3)).stripTrailingZeros().toPlainString();
    }
}
