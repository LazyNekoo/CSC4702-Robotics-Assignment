package robot.kinematics;

/**
 * An immutable 2-D point (x, y) in world units.
 * Named Vec2 to avoid clashing with javafx.geometry.Point2D.
 */
public record Vec2(double x, double y) {

    public static final Vec2 ORIGIN = new Vec2(0, 0);

    /** Euclidean distance to another point. Also used later as the GA fitness. */
    public double distanceTo(Vec2 other) {
        return Math.hypot(x - other.x, y - other.y);
    }

    @Override
    public String toString() {
        return String.format("(%.4f, %.4f)", x, y);
    }
}
