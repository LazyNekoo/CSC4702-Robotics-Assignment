package robot.ga;

import org.junit.jupiter.api.Test;
import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class GeneticAlgorithmTest {

    private final RobotArm2D arm = new RobotArm2D(10, 10);

    private List<GenerationResult> solve(double x, double y) {
        return new GeneticAlgorithm(arm, GAConfig.defaults()).run(new Vec2(x, y));
    }

    @Test
    void assignmentTargetsConvergeBelowOneHundredth() {
        double[][] targets = {{12, 5}, {-8, 10}, {5, -14}, {19.5, 0}};
        for (double[] t : targets) {
            List<GenerationResult> h = solve(t[0], t[1]);
            GenerationResult last = h.get(h.size() - 1);
            assertTrue(last.error() < 0.01, "target " + t[0] + "," + t[1] + " error " + last.error());
            // reported position must really be FK of the reported angles
            assertEquals(last.endEffector().distanceTo(arm.endEffector(last.theta1(), last.theta2())), 0, 1e-12);
        }
    }

    @Test
    void errorNeverGetsWorseBecauseOfElitism() {
        List<GenerationResult> h = solve(12, 5);
        for (int i = 1; i < h.size(); i++) {
            assertTrue(h.get(i).error() <= h.get(i - 1).error() + 1e-12);
        }
    }

    @Test
    void sameSeedGivesSameRun() {
        assertEquals(solve(-8, 10), solve(-8, 10));
    }

    @Test
    void unreachableTargetIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> solve(25, 0));
        // a1 != a2 leaves a hole in the middle
        RobotArm2D uneven = new RobotArm2D(10, 4);
        assertThrows(IllegalArgumentException.class,
                () -> new GeneticAlgorithm(uneven, GAConfig.defaults()).run(new Vec2(2, 0)));
    }

    @Test
    void wrapKeepsAnglesInRange() {
        assertEquals(-170, Chromosome.wrap(190), 1e-12);
        assertEquals(170, Chromosome.wrap(-190), 1e-12);
        assertEquals(0, Chromosome.wrap(360), 1e-12);
    }
}
