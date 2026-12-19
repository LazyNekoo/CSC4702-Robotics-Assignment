package robot.kinematics;

/**
 * A 3x3 homogeneous transformation matrix for planar (2-D) frames:
 *
 * <pre>
 *   | cos(t)  -sin(t)  tx |
 *   | sin(t)   cos(t)  ty |
 *   |   0        0      1 |
 * </pre>
 *
 * Immutable: every operation returns a new matrix.
 */
public final class TransformMatrix {

    private final double[][] m = new double[3][3];

    private TransformMatrix(double[][] values) {
        for (int r = 0; r < 3; r++) {
            System.arraycopy(values[r], 0, m[r], 0, 3);
        }
    }

    public static TransformMatrix identity() {
        return new TransformMatrix(new double[][] {
                {1, 0, 0},
                {0, 1, 0},
                {0, 0, 1}
        });
    }

    /** General form: rotation by thetaRad, translation (tx, ty). */
    public static TransformMatrix of(double thetaRad, double tx, double ty) {
        double c = Math.cos(thetaRad);
        double s = Math.sin(thetaRad);
        return new TransformMatrix(new double[][] {
                {c, -s, tx},
                {s,  c, ty},
                {0,  0,  1}
        });
    }

    /**
     * Transform from frame {i-1} to frame {i} for one revolute link:
     * rotate by the joint angle, then move along the rotated x-axis by the link length.
     * Translation is therefore (L cos t, L sin t).
     */
    public static TransformMatrix link(double jointAngleDeg, double length) {
        double t = Math.toRadians(jointAngleDeg);
        return of(t, length * Math.cos(t), length * Math.sin(t));
    }

    /** Standard 3x3 matrix product: this * other. Written out explicitly on purpose. */
    public TransformMatrix multiply(TransformMatrix other) {
        double[][] result = new double[3][3];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                double sum = 0;
                for (int k = 0; k < 3; k++) {
                    sum += this.m[r][k] * other.m[k][c];
                }
                result[r][c] = sum;
            }
        }
        return new TransformMatrix(result);
    }

    /** P_A = T * P_B, with P written in homogeneous form (x, y, 1). */
    public Vec2 transformPoint(Vec2 p) {
        double x = m[0][0] * p.x() + m[0][1] * p.y() + m[0][2];
        double y = m[1][0] * p.x() + m[1][1] * p.y() + m[1][2];
        return new Vec2(x, y);
    }

    /** The origin of the child frame, expressed in the parent frame. */
    public Vec2 origin() {
        return transformPoint(Vec2.ORIGIN);
    }

    public double get(int row, int col) {
        return m[row][col];
    }

    /** Multi-line text form, useful for console output and the report. */
    public String toPrettyString() {
        StringBuilder sb = new StringBuilder();
        for (int r = 0; r < 3; r++) {
            sb.append(String.format("| %9.4f %9.4f %9.4f |%n", clean(m[r][0]), clean(m[r][1]), clean(m[r][2])));
        }
        return sb.toString();
    }

    /** Avoids printing "-0.0000". */
    private static double clean(double v) {
        return Math.abs(v) < 5e-5 ? 0.0 : v;
    }

    @Override
    public String toString() {
        return toPrettyString();
    }
}
