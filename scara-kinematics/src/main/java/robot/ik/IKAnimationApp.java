package robot.ik;

import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.scene.Scene;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.ScrollPane;
import javafx.scene.control.Slider;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.FlowPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.stage.Stage;
import robot.fk.ArmCanvas;
import robot.ga.GAConfig;
import robot.ga.GeneticAlgorithm;
import robot.ga.GenerationResult;
import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.util.List;

/**
 * Part B (optional): animates the best arm pose of every generation while the GA closes in on the target.
 * The GA itself is robot.ga.GeneticAlgorithm; this class only displays its history.
 */
public class IKAnimationApp extends Application {

    private static final double[][] TEST_TARGETS = {{12, 5}, {-8, 10}, {5, -14}, {19.5, 0}};
    private static final double PLAY_SECONDS = 6.0;
    private static final double PASS_LIMIT = 0.01;

    private final TextField xField = field("12");
    private final TextField yField = field("5");
    private final TextField a1Field = field("10");
    private final TextField a2Field = field("10");

    private final Button solveButton = new Button("Solve");
    private final Button replayButton = new Button("Replay");
    private final Label errorLabel = new Label();
    private final Slider genSlider = new Slider(0, 1, 0);

    private final Label genValue = readout();
    private final Label anglesValue = readout();
    private final Label positionValue = readout();
    private final Label errorValue = readout();
    private final Label statusValue = new Label("Enter a target and press Solve.");

    private final GAConfig config = GAConfig.defaults();
    private ArmCanvas armCanvas;
    private final ConvergenceChart chart = new ConvergenceChart();

    private RobotArm2D arm = new RobotArm2D(10, 10);
    private List<GenerationResult> history = List.of();
    private AnimationTimer timer;
    private boolean syncing;

    public static void main(String[] args) {
        launch(args);
    }

    @Override
    public void start(Stage stage) {
        armCanvas = new ArmCanvas(arm);
        armCanvas.setShowLabels(false);

        BorderPane right = new BorderPane();
        right.setCenter(armCanvas);
        right.setBottom(chart);

        BorderPane root = new BorderPane();
        root.setLeft(buildSidePanel());
        root.setCenter(right);
        root.getStyleClass().add("root-pane");

        solveButton.setOnAction(e -> solve());
        replayButton.setOnAction(e -> play());
        for (TextField f : new TextField[] {xField, yField, a1Field, a2Field}) f.setOnAction(e -> solve());
        genSlider.valueProperty().addListener((o, a, b) -> {
            if (syncing) return;
            stopTimer();
            show((int) Math.round(b.doubleValue()));
        });
        replayButton.setDisable(true);
        genSlider.setDisable(true);

        Scene scene = new Scene(root, 1180, 800);
        scene.getStylesheets().add(ArmCanvas.class.getResource("styles.css").toExternalForm());
        stage.setTitle("SCARA inverse kinematics (genetic algorithm)");
        stage.setMinWidth(900);
        stage.setMinHeight(640);
        stage.setScene(scene);
        stage.show();

        solve();
    }

    private ScrollPane buildSidePanel() {
        Label title = new Label("Inverse kinematics");
        title.getStyleClass().add("title");
        Label intro = new Label("A genetic algorithm searches for the joint angles that put the end-effector on the target.");
        intro.getStyleClass().add("intro");
        intro.setWrapText(true);

        GridPane target = new GridPane();
        target.getStyleClass().add("form-grid");
        target.add(label("x"), 0, 0);
        target.add(xField, 1, 0);
        target.add(label("y"), 2, 0);
        target.add(yField, 3, 0);

        FlowPane presets = new FlowPane(8, 8);
        for (double[] t : TEST_TARGETS) {
            Button b = new Button("(" + trim(t[0]) + ", " + trim(t[1]) + ")");
            b.getStyleClass().add("chip");
            b.setOnAction(e -> {
                xField.setText(trim(t[0]));
                yField.setText(trim(t[1]));
                solve();
            });
            presets.getChildren().add(b);
        }

        GridPane lengths = new GridPane();
        lengths.getStyleClass().add("form-grid");
        lengths.add(label("a1"), 0, 0);
        lengths.add(a1Field, 1, 0);
        lengths.add(label("a2"), 2, 0);
        lengths.add(a2Field, 3, 0);

        solveButton.getStyleClass().add("primary");
        solveButton.setDefaultButton(true);
        solveButton.setMaxWidth(Double.MAX_VALUE);
        replayButton.setMaxWidth(Double.MAX_VALUE);
        HBox buttons = new HBox(8, solveButton, replayButton);
        HBox.setHgrow(solveButton, Priority.ALWAYS);
        HBox.setHgrow(replayButton, Priority.ALWAYS);

        errorLabel.getStyleClass().add("error");
        errorLabel.setWrapText(true);
        errorLabel.setManaged(false);
        errorLabel.setVisible(false);

        statusValue.getStyleClass().add("status");
        statusValue.setWrapText(true);

        GridPane readouts = new GridPane();
        readouts.getStyleClass().add("readout-grid");
        addReadout(readouts, 0, "Generation", genValue);
        addReadout(readouts, 1, "Angles", anglesValue);
        addReadout(readouts, 2, "End-effector", positionValue);
        addReadout(readouts, 3, "Error", errorValue);
        positionValue.getStyleClass().add("end-effector");

        genSlider.setBlockIncrement(1);
        Label sliderCaption = new Label("Step through generations");
        sliderCaption.getStyleClass().add("matrix-caption");

        Label params = new Label(
                "Population " + config.populationSize()
                        + "\nTournament selection, k = " + config.tournamentSize()
                        + "\nUniform crossover, rate " + config.crossoverRate()
                        + "\nGaussian mutation, rate " + config.mutationRate()
                        + "\nSigma " + config.initialSigma() + "° shrinking by " + config.sigmaDecay() + " per generation"
                        + "\nElitism " + config.elitism() + ", seed " + config.seed()
                        + "\nStops below " + config.tolerance() + " or after " + config.maxGenerations() + " generations");
        params.getStyleClass().add("matrix");

        VBox panel = new VBox(title, intro,
                section("Target"), target, presets,
                section("Arm lengths"), lengths,
                errorLabel, buttons,
                section("Result"), statusValue, readouts, sliderCaption, genSlider,
                section("GA parameters"), params);
        panel.getStyleClass().add("side-panel");

        ScrollPane scroll = new ScrollPane(panel);
        scroll.setFitToWidth(true);
        scroll.setHbarPolicy(ScrollPane.ScrollBarPolicy.NEVER);
        scroll.getStyleClass().add("side-scroll");
        scroll.setPrefWidth(370);
        scroll.setMinWidth(370);
        return scroll;
    }

    // ------------------------------------------------------------ behaviour

    private void solve() {
        stopTimer();
        Double x = parse(xField.getText()), y = parse(yField.getText());
        Double a1 = parse(a1Field.getText()), a2 = parse(a2Field.getText());
        if (x == null || y == null) {
            showError("Enter the target x and y as numbers, for example 12 and 5.");
            return;
        }
        if (a1 == null || a2 == null || a1 <= 0 || a2 <= 0) {
            showError("Enter a1 and a2 as lengths greater than 0.");
            return;
        }
        arm = new RobotArm2D(a1, a2);
        armCanvas.setArm(arm);
        Vec2 target = new Vec2(x, y);
        armCanvas.setTarget(target);
        armCanvas.clearTrace();

        try {
            history = new GeneticAlgorithm(arm, config).run(target);
        } catch (IllegalArgumentException e) {
            history = List.of();
            chart.setData(history);
            replayButton.setDisable(true);
            genSlider.setDisable(true);
            statusValue.setText("No solution.");
            showError(String.format("The arm can only reach points %.2f to %.2f units from the base. "
                    + "Move the target into that ring or change a1 and a2.", arm.minReach(), arm.maxReach()));
            return;
        }
        clearError();
        chart.setData(history);
        replayButton.setDisable(false);
        genSlider.setDisable(false);
        genSlider.setMax(history.size() - 1);
        play();
    }

    /** Walks through the generations in about PLAY_SECONDS, drawing the end-effector path as it goes. */
    private void play() {
        stopTimer();
        if (history.isEmpty()) return;
        armCanvas.clearTrace();
        int last = history.size() - 1;
        timer = new AnimationTimer() {
            private long start = -1;
            private int drawn = -1;

            @Override
            public void handle(long now) {
                if (start < 0) start = now;
                double t = Math.min(1.0, (now - start) / 1e9 / PLAY_SECONDS);
                int upTo = (int) Math.round(t * last);
                for (int i = drawn + 1; i <= upTo; i++) armCanvas.addTracePoint(history.get(i).endEffector());
                drawn = upTo;
                show(upTo);
                if (t >= 1.0) stopTimer();
            }
        };
        timer.start();
    }

    private void stopTimer() {
        if (timer != null) {
            timer.stop();
            timer = null;
        }
    }

    private void show(int index) {
        if (history.isEmpty()) return;
        index = Math.max(0, Math.min(index, history.size() - 1));
        GenerationResult r = history.get(index);
        armCanvas.setPose(r.theta1(), r.theta2());
        chart.setShown(index);

        genValue.setText(index + " of " + (history.size() - 1));
        anglesValue.setText(String.format("θ1 %.4f°, θ2 %.4f°", r.theta1(), r.theta2()));
        positionValue.setText(r.endEffector().toString());
        errorValue.setText(String.format("%.6f", r.error()));

        if (index == history.size() - 1) {
            statusValue.setText(r.error() < PASS_LIMIT
                    ? String.format("Converged: error %.6f is below %.2f.", r.error(), PASS_LIMIT)
                    : String.format("Stopped with error %.6f, above %.2f.", r.error(), PASS_LIMIT));
        } else {
            statusValue.setText("Searching… best error so far " + String.format("%.4f", r.error()));
        }

        syncing = true;
        genSlider.setValue(index);
        syncing = false;
    }

    // ------------------------------------------------------------ helpers

    private void showError(String message) {
        errorLabel.setText(message);
        errorLabel.setManaged(true);
        errorLabel.setVisible(true);
    }

    private void clearError() {
        errorLabel.setManaged(false);
        errorLabel.setVisible(false);
    }

    private static Double parse(String text) {
        try {
            double v = Double.parseDouble(text.trim());
            return Double.isFinite(v) ? v : null;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static String trim(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v);
    }

    private static TextField field(String value) {
        TextField f = new TextField(value);
        f.setPrefColumnCount(5);
        f.getStyleClass().add("number-field");
        return f;
    }

    private static Label label(String text) {
        Label l = new Label(text);
        l.getStyleClass().add("field-label");
        return l;
    }

    private static Label section(String text) {
        Label l = new Label(text);
        l.getStyleClass().add("section");
        l.setMaxWidth(Double.MAX_VALUE);
        return l;
    }

    private static Label readout() {
        Label l = new Label();
        l.getStyleClass().add("readout-value");
        return l;
    }

    private static void addReadout(GridPane grid, int row, String key, Label value) {
        Label k = new Label(key);
        k.getStyleClass().add("readout-key");
        grid.add(k, 0, row);
        grid.add(value, 1, row);
    }
}
