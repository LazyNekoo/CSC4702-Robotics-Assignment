package robot.kinematics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Checks the matrix-based FK against the closed-form formulas.
 * The closed form is used ONLY here, as an independent check.
 */
class RobotArm2DTest {

    private static final double EPS = 1e-9;

    @Test
    void matchesClosedFormOverManyAngles() {
        RobotArm2D arm = new RobotArm2D(10, 8);
        for (int q1 = -180; q1 <= 180; q1 += 15) {
            for (int q2 = -180; q2 <= 180; q2 += 15) {
                double r1 = Math.toRadians(q1);
                double r12 = Math.toRadians(q1 + q2);
                double x = 10 * Math.cos(r1) + 8 * Math.cos(r12);
                double y = 10 * Math.sin(r1) + 8 * Math.sin(r12);

                Vec2 ee = arm.endEffector(q1, q2);
                assertEquals(x, ee.x(), EPS);
                assertEquals(y, ee.y(), EPS);

                Vec2 j2 = arm.jointTwo(q1);
                assertEquals(10 * Math.cos(r1), j2.x(), EPS);
                assertEquals(10 * Math.sin(r1), j2.y(), EPS);
            }
        }
    }

    @Test
    void homePoseIsStretchedAlongX() {
        RobotArm2D arm = new RobotArm2D(10, 8);
        Vec2 ee = arm.endEffector(0, 0);
        assertEquals(18, ee.x(), EPS);
        assertEquals(0, ee.y(), EPS);
    }

    @Test
    void reachCheck() {
        RobotArm2D arm = new RobotArm2D(10, 8);
        assertTrue(arm.canReach(new Vec2(12, 5)));
        assertFalse(arm.canReach(new Vec2(30, 0)));
        assertFalse(arm.canReach(new Vec2(1, 0)));
    }
}
