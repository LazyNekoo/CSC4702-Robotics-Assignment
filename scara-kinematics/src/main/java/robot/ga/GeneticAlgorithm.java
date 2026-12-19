package robot.ga;

import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

/**
 * Genetic algorithm for the inverse kinematics of a 2-link arm.
 * Finds (theta1, theta2) whose forward-kinematics end-effector position is closest to a target.
 *
 * Operators: tournament selection, uniform crossover, Gaussian mutation with a shrinking sigma,
 * and elitism. Fitness = Euclidean distance to the target (computed with RobotArm2D).
 */
public final class GeneticAlgorithm {

    private final RobotArm2D arm;
    private final GAConfig config;

    public GeneticAlgorithm(RobotArm2D arm, GAConfig config) {
        this.arm = arm;
        this.config = config;
    }

    /** Runs the GA and returns one result per generation (generation 0 is the random start). */
    public List<GenerationResult> run(Vec2 target) {
        return run(target, r -> { });
    }

    /** Same, but calls {@code onGeneration} as each generation finishes (for live output). */
    public List<GenerationResult> run(Vec2 target, Consumer<GenerationResult> onGeneration) {
        if (!arm.canReach(target)) {
            throw new IllegalArgumentException(String.format(
                    "Target %s is unreachable: it must be %.4f to %.4f units from the base.",
                    target, arm.minReach(), arm.maxReach()));
        }

        Random rng = new Random(config.seed());
        Population pop = Population.random(config.populationSize(), rng);
        pop.evaluate(arm, target);

        List<GenerationResult> history = new ArrayList<>();
        record(history, onGeneration, 0, pop);

        for (int gen = 1; gen <= config.maxGenerations(); gen++) {
            if (pop.best().fitness() < config.tolerance()) break;
            double sigma = Math.max(config.minSigma(), config.initialSigma() * Math.pow(config.sigmaDecay(), gen));
            pop = nextGeneration(pop, sigma, rng);
            pop.evaluate(arm, target);
            record(history, onGeneration, gen, pop);
        }
        return history;
    }

    private Population nextGeneration(Population pop, double sigma, Random rng) {
        List<Chromosome> next = new ArrayList<>(pop.size());

        // Elitism: best chromosomes survive untouched (population is sorted best-first).
        for (int i = 0; i < config.elitism(); i++) {
            next.add(new Chromosome(pop.get(i).theta1(), pop.get(i).theta2()));
        }

        while (next.size() < pop.size()) {
            Chromosome p1 = pop.tournament(config.tournamentSize(), rng);
            Chromosome p2 = pop.tournament(config.tournamentSize(), rng);
            double[] child = crossover(p1, p2, rng);
            mutate(child, sigma, rng);
            next.add(new Chromosome(child[0], child[1]));
        }
        return new Population(next);
    }

    /** Uniform crossover: each gene comes from either parent with equal chance. */
    private double[] crossover(Chromosome a, Chromosome b, Random rng) {
        double[] child = new double[Chromosome.GENES];
        boolean cross = rng.nextDouble() < config.crossoverRate();
        for (int i = 0; i < child.length; i++) {
            child[i] = (cross && rng.nextBoolean()) ? b.gene(i) : a.gene(i);
        }
        return child;
    }

    /** Gaussian mutation: each gene is nudged by N(0, sigma) with probability mutationRate. */
    private void mutate(double[] genes, double sigma, Random rng) {
        for (int i = 0; i < genes.length; i++) {
            if (rng.nextDouble() < config.mutationRate()) {
                genes[i] += rng.nextGaussian() * sigma;
            }
        }
    }

    private void record(List<GenerationResult> history, Consumer<GenerationResult> sink, int gen, Population pop) {
        Chromosome best = pop.best();
        GenerationResult r = new GenerationResult(gen, best.theta1(), best.theta2(),
                arm.endEffector(best.theta1(), best.theta2()), best.fitness(), pop.averageFitness());
        history.add(r);
        sink.accept(r);
    }
}
