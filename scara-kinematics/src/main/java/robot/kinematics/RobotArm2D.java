package robot.kinematics;

/**
 * A planar 2-link SCARA arm.
 * Joint 1 sits fixed at the world origin. Angles are in degrees;
 * q2 is measured relative to link 1.
 *
 * Forward kinematics uses homogeneous transformation matrices only:
 *   T01 = link(q1, a1)   frame {0} -> frame {1} (frame {1} sits at joint 2)
 *   T12 = link(q2, a2)   frame {1} -> frame {2} (frame {2} sits at the end-effector)
 *   T02 = T01 * T12
 */
public final class RobotArm2D {

    private final double a1;
    private final double a2;

    public RobotArm2D(double a1, double a2) {
        if (a1 <= 0 || a2 <= 0) {
            throw new IllegalArgumentException("Arm lengths must be greater than 0.");
        }
        this.a1 = a1;
        this.a2 = a2;
    }

    public double getA1() { return a1; }
    public double getA2() { return a2; }

    public double maxReach() { return a1 + a2; }
    public double minReach() { return Math.abs(a1 - a2); }

    public TransformMatrix t01(double q1Deg) {
        return TransformMatrix.link(q1Deg, a1);
    }

    public TransformMatrix t12(double q2Deg) {
        return TransformMatrix.link(q2Deg, a2);
    }

    public TransformMatrix t02(double q1Deg, double q2Deg) {
        return t01(q1Deg).multiply(t12(q2Deg));
    }

    /** Position of the second joint (where q2 rotates). */
    public Vec2 jointTwo(double q1Deg) {
        return t01(q1Deg).origin();
    }

    /** Position of the end-effector. */
    public Vec2 endEffector(double q1Deg, double q2Deg) {
        return t02(q1Deg, q2Deg).origin();
    }

    /** True if a target point lies inside the arm's reachable ring. */
    public boolean canReach(Vec2 target) {
        double d = Math.hypot(target.x(), target.y());
        return d <= maxReach() + 1e-9 && d >= minReach() - 1e-9;
    }
}
