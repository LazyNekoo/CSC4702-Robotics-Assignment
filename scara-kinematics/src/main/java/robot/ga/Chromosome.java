package robot.ga;

import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

/**
 * One candidate solution: the two joint angles {theta1, theta2} in degrees, each in [-180, 180].
 * Fitness is the Euclidean distance between the target and the end-effector position
 * obtained from forward kinematics (RobotArm2D). Lower is better; 0 is perfect.
 */
public final class Chromosome implements Comparable<Chromosome> {

    public static final int GENES = 2;

    private final double[] genes = new double[GENES];
    private double fitness = Double.NaN;

    public Chromosome(double theta1, double theta2) {
        genes[0] = wrap(theta1);
        genes[1] = wrap(theta2);
    }

    public double theta1() { return genes[0]; }
    public double theta2() { return genes[1]; }
    public double gene(int i) { return genes[i]; }

    /** Computes (and caches) the fitness against a target. */
    public double evaluate(RobotArm2D arm, Vec2 target) {
        fitness = arm.endEffector(genes[0], genes[1]).distanceTo(target);
        return fitness;
    }

    public double fitness() {
        if (Double.isNaN(fitness)) throw new IllegalStateException("Chromosome not evaluated yet");
        return fitness;
    }

    /** Wraps any angle into [-180, 180). */
    public static double wrap(double deg) {
        double a = (deg + 180.0) % 360.0;
        if (a < 0) a += 360.0;
        return a - 180.0;
    }

    /** Best (lowest error) first. */
    @Override
    public int compareTo(Chromosome o) {
        return Double.compare(fitness(), o.fitness());
    }

    @Override
    public String toString() {
        return String.format("[theta1=%.4f, theta2=%.4f]", genes[0], genes[1]);
    }
}
