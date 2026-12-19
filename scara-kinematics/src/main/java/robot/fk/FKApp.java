package robot.fk;

import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Scene;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.ScrollPane;
import javafx.scene.control.Slider;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.stage.Stage;
import robot.kinematics.RobotArm2D;
import robot.kinematics.TransformMatrix;
import robot.kinematics.Vec2;

/**
 * Part A: Forward kinematics of a 2-link SCARA arm.
 *
 * The user enters q1, q2 (degrees) and a1, a2. The app computes
 * T01, T12 and T02 = T01 * T12, draws the pose, and can play the motion
 * from the home pose (0, 0) to the entered pose and reverse it back.
 */
public class FKApp extends Application {

    private static final double MOTION_SECONDS = 2.0;

    // Inputs
    private final TextField q1Field = numberField("45");
    private final TextField q2Field = numberField("30");
    private final TextField a1Field = numberField("10");
    private final TextField a2Field = numberField("8");
    private final Slider q1Slider = angleSlider(45);
    private final Slider q2Slider = angleSlider(30);

    private final Button drawButton = new Button("Draw pose");
    private final Button playButton = new Button("Play motion");
    private final Button reverseButton = new Button("Reverse motion");
    private final Label errorLabel = new Label();

    // Outputs
    private final Label currentAnglesValue = new Label();
    private final Label jointTwoValue = new Label();
    private final Label endEffectorValue = new Label();
    private final Label t01Value = matrixLabel();
    private final Label t12Value = matrixLabel();
    private final Label t02Value = matrixLabel();

    private RobotArm2D arm = new RobotArm2D(10, 8);
    private ArmCanvas armCanvas;

    // Pose currently on screen (changes during animation)
    private double shownQ1 = 45;
    private double shownQ2 = 30;

    private boolean syncing = false; // stops slider <-> field feedback loops
    private AnimationTimer timer;

    public static void main(String[] args) {
        launch(args);
    }

    @Override
    public void start(Stage stage) {
        armCanvas = new ArmCanvas(arm);

        BorderPane root = new BorderPane();
        root.setLeft(buildSidePanel());
        root.setCenter(armCanvas);
        root.getStyleClass().add("root-pane");

        wireEvents();
        drawPose();

        Scene scene = new Scene(root, 1180, 760);
        scene.getStylesheets().add(getClass().getResource("styles.css").toExternalForm());
        stage.setTitle("SCARA forward kinematics");
        stage.setMinWidth(900);
        stage.setMinHeight(600);
        stage.setScene(scene);
        stage.show();
    }

    // ---------------------------------------------------------------- layout

    private ScrollPane buildSidePanel() {
        Label title = new Label("SCARA forward kinematics");
        title.getStyleClass().add("title");
        Label intro = new Label("Set the joint angles and arm lengths, then draw the pose or play the motion from the home position.");
        intro.getStyleClass().add("intro");
        intro.setWrapText(true);

        GridPane angles = new GridPane();
        angles.getStyleClass().add("form-grid");
        addAngleRow(angles, 0, "q1 (°)", q1Field, q1Slider);
        addAngleRow(angles, 1, "q2 (°)", q2Field, q2Slider);

        GridPane lengths = new GridPane();
        lengths.getStyleClass().add("form-grid");
        lengths.add(fieldLabel("a1"), 0, 0);
        lengths.add(a1Field, 1, 0);
        lengths.add(fieldLabel("a2"), 2, 0);
        lengths.add(a2Field, 3, 0);

        drawButton.getStyleClass().add("primary");
        drawButton.setDefaultButton(true);
        HBox motionButtons = new HBox(8, playButton, reverseButton);
        HBox.setHgrow(playButton, Priority.ALWAYS);
        HBox.setHgrow(reverseButton, Priority.ALWAYS);
        playButton.setMaxWidth(Double.MAX_VALUE);
        reverseButton.setMaxWidth(Double.MAX_VALUE);
        drawButton.setMaxWidth(Double.MAX_VALUE);

        errorLabel.getStyleClass().add("error");
        errorLabel.setWrapText(true);
        errorLabel.setManaged(false);
        errorLabel.setVisible(false);

        GridPane positions = new GridPane();
        positions.getStyleClass().add("readout-grid");
        positions.add(readoutKey("Joint 1"), 0, 0);
        positions.add(readoutValue(new Label("(0.0000, 0.0000) fixed")), 1, 0);
        positions.add(readoutKey("Joint 2"), 0, 1);
        positions.add(readoutValue(jointTwoValue), 1, 1);
        positions.add(readoutKey("End-effector"), 0, 2);
        positions.add(readoutValue(endEffectorValue), 1, 2);
        positions.add(readoutKey("Shown angles"), 0, 3);
        positions.add(readoutValue(currentAnglesValue), 1, 3);
        endEffectorValue.getStyleClass().add("end-effector");

        VBox matrices = new VBox(10,
                matrixBlock("T01  (frame 0 to joint 2)", t01Value),
                matrixBlock("T12  (joint 2 to end-effector)", t12Value),
                matrixBlock("T02 = T01 · T12", t02Value));

        VBox panel = new VBox(
                title, intro,
                section("Joint angles"), angles,
                section("Arm lengths"), lengths,
                errorLabel,
                drawButton, motionButtons,
                section("Positions"), positions,
                section("Transformation matrices"), matrices);
        panel.getStyleClass().add("side-panel");

        ScrollPane scroll = new ScrollPane(panel);
        scroll.setFitToWidth(true);
        scroll.setHbarPolicy(ScrollPane.ScrollBarPolicy.NEVER);
        scroll.getStyleClass().add("side-scroll");
        scroll.setPrefWidth(370);
        scroll.setMinWidth(370);
        return scroll;
    }

    private void addAngleRow(GridPane grid, int row, String name, TextField field, Slider slider) {
        grid.add(fieldLabel(name), 0, row);
        grid.add(field, 1, row);
        grid.add(slider, 2, row);
        GridPane.setHgrow(slider, Priority.ALWAYS);
    }

    // ---------------------------------------------------------------- events

    private void wireEvents() {
        linkFieldAndSlider(q1Field, q1Slider);
        linkFieldAndSlider(q2Field, q2Slider);

        drawButton.setOnAction(e -> drawPose());
        a1Field.setOnAction(e -> drawPose());
        a2Field.setOnAction(e -> drawPose());
        playButton.setOnAction(e -> playMotion());
        reverseButton.setOnAction(e -> reverseMotion());
    }

    /** Dragging a slider updates the field and redraws live; typing + Enter updates the slider. */
    private void linkFieldAndSlider(TextField field, Slider slider) {
        slider.valueProperty().addListener((obs, oldV, newV) -> {
            if (syncing) return;
            syncing = true;
            field.setText(String.format("%.1f", newV.doubleValue()));
            syncing = false;
            drawPose();
        });
        field.setOnAction(e -> {
            Double v = parse(field.getText());
            if (v != null && !syncing) {
                syncing = true;
                slider.setValue(Math.max(-180, Math.min(180, v)));
                syncing = false;
            }
            drawPose();
        });
    }

    /** Reads all inputs. Returns null (and shows a message) if any input is invalid. */
    private double[] readInputs() {
        Double q1 = parse(q1Field.getText());
        Double q2 = parse(q2Field.getText());
        Double a1 = parse(a1Field.getText());
        Double a2 = parse(a2Field.getText());

        if (q1 == null || q2 == null) {
            showError("Enter q1 and q2 as numbers in degrees, for example 45 or -30.5.");
            return null;
        }
        if (a1 == null || a2 == null || a1 <= 0 || a2 <= 0) {
            showError("Enter a1 and a2 as lengths greater than 0.");
            return null;
        }
        clearError();
        return new double[] {q1, q2, a1, a2};
    }

    private void drawPose() {
        stopAnimation();
        double[] in = readInputs();
        if (in == null) return;
        applyArm(in[2], in[3]);
        armCanvas.clearTrace();
        showPose(in[0], in[1]);
    }

    /** Animates from the home pose (0°, 0°) to the entered pose. */
    private void playMotion() {
        double[] in = readInputs();
        if (in == null) return;
        applyArm(in[2], in[3]);
        armCanvas.clearTrace();
        animate(0, 0, in[0], in[1]);
    }

    /** Animates from the pose on screen back to the home pose, retracing the path. */
    private void reverseMotion() {
        double[] in = readInputs();
        if (in == null) return;
        applyArm(in[2], in[3]);
        animate(shownQ1, shownQ2, 0, 0);
    }

    private void animate(double fromQ1, double fromQ2, double toQ1, double toQ2) {
        stopAnimation();
        setControlsDisabled(true);
        timer = new AnimationTimer() {
            private long startNanos = -1;

            @Override
            public void handle(long now) {
                if (startNanos < 0) startNanos = now;
                double t = Math.min(1.0, (now - startNanos) / 1e9 / MOTION_SECONDS);
                double eased = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2; // ease in-out
                double q1 = fromQ1 + (toQ1 - fromQ1) * eased;
                double q2 = fromQ2 + (toQ2 - fromQ2) * eased;
                armCanvas.addTracePoint(arm.endEffector(q1, q2));
                showPose(q1, q2);
                if (t >= 1.0) {
                    stopAnimation();
                }
            }
        };
        timer.start();
    }

    private void stopAnimation() {
        if (timer != null) {
            timer.stop();
            timer = null;
        }
        setControlsDisabled(false);
    }

    private void setControlsDisabled(boolean disabled) {
        for (javafx.scene.Node n : new javafx.scene.Node[] {
                q1Field, q2Field, a1Field, a2Field, q1Slider, q2Slider, drawButton, playButton}) {
            n.setDisable(disabled);
        }
        reverseButton.setDisable(disabled || (shownQ1 == 0 && shownQ2 == 0));
    }

    private void applyArm(double a1, double a2) {
        if (arm.getA1() != a1 || arm.getA2() != a2) {
            arm = new RobotArm2D(a1, a2);
            armCanvas.setArm(arm);
        }
    }

    /** Computes FK with the matrices and refreshes the drawing and every readout. */
    private void showPose(double q1, double q2) {
        shownQ1 = q1;
        shownQ2 = q2;

        TransformMatrix t01 = arm.t01(q1);
        TransformMatrix t12 = arm.t12(q2);
        TransformMatrix t02 = t01.multiply(t12);
        Vec2 j2 = t01.origin();
        Vec2 ee = t02.origin();

        t01Value.setText(formatMatrix(t01));
        t12Value.setText(formatMatrix(t12));
        t02Value.setText(formatMatrix(t02));
        jointTwoValue.setText(j2.toString());
        endEffectorValue.setText(ee.toString());
        currentAnglesValue.setText(String.format("q1 = %.2f°, q2 = %.2f°", q1, q2));

        armCanvas.setPose(q1, q2);
        if (timer == null) {
            reverseButton.setDisable(q1 == 0 && q2 == 0);
        }
    }

    // ---------------------------------------------------------------- helpers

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

    private static String formatMatrix(TransformMatrix m) {
        StringBuilder sb = new StringBuilder();
        for (int r = 0; r < 3; r++) {
            sb.append(String.format("%9.4f %9.4f %9.4f", clean(m.get(r, 0)), clean(m.get(r, 1)), clean(m.get(r, 2))));
            if (r < 2) sb.append('\n');
        }
        return sb.toString();
    }

    private static double clean(double v) {
        return Math.abs(v) < 5e-5 ? 0.0 : v;
    }

    private static TextField numberField(String value) {
        TextField f = new TextField(value);
        f.setPrefColumnCount(5);
        f.getStyleClass().add("number-field");
        return f;
    }

    private static Slider angleSlider(double value) {
        Slider s = new Slider(-180, 180, value);
        s.setMajorTickUnit(90);
        s.setBlockIncrement(1);
        return s;
    }

    private static Label fieldLabel(String text) {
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

    private static Label readoutKey(String text) {
        Label l = new Label(text);
        l.getStyleClass().add("readout-key");
        return l;
    }

    private static Label readoutValue(Label l) {
        l.getStyleClass().add("readout-value");
        return l;
    }

    private static Label matrixLabel() {
        Label l = new Label();
        l.getStyleClass().add("matrix");
        return l;
    }

    private static VBox matrixBlock(String caption, Label matrix) {
        Label c = new Label(caption);
        c.getStyleClass().add("matrix-caption");
        VBox box = new VBox(4, c, matrix);
        box.setPadding(new Insets(0));
        return box;
    }
}
