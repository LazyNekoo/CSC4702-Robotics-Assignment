package robot.ga;

/**
 * All genetic algorithm parameters in one place (the report lists these).
 *
 * @param populationSize  number of chromosomes per generation
 * @param crossoverRate   probability that two parents are crossed (otherwise copied)
 * @param mutationRate    probability that each gene is perturbed
 * @param initialSigma    starting standard deviation of the Gaussian mutation, in degrees
 * @param sigmaDecay      sigma is multiplied by this every generation (shrinks the search)
 * @param minSigma        floor for sigma, in degrees
 * @param elitism         how many best chromosomes pass unchanged to the next generation
 * @param tournamentSize  k in tournament selection
 * @param maxGenerations  hard stop
 * @param tolerance       stop early once the best error is below this
 * @param seed            random seed (fixed so screenshots can be reproduced)
 */
public record GAConfig(
        int populationSize,
        double crossoverRate,
        double mutationRate,
        double initialSigma,
        double sigmaDecay,
        double minSigma,
        int elitism,
        int tournamentSize,
        int maxGenerations,
        double tolerance,
        long seed) {

    public GAConfig {
        if (populationSize < 4) throw new IllegalArgumentException("populationSize must be at least 4");
        if (elitism < 0 || elitism >= populationSize) throw new IllegalArgumentException("elitism out of range");
        if (tournamentSize < 1) throw new IllegalArgumentException("tournamentSize must be at least 1");
        if (maxGenerations < 1) throw new IllegalArgumentException("maxGenerations must be at least 1");
        if (crossoverRate < 0 || crossoverRate > 1 || mutationRate < 0 || mutationRate > 1) {
            throw new IllegalArgumentException("rates must be between 0 and 1");
        }
    }

    /** The parameters agreed for the assignment. */
    public static GAConfig defaults() {
        return new GAConfig(100, 0.8, 0.2, 10.0, 0.98, 0.0005, 2, 3, 500, 0.001, 42L);
    }

    public GAConfig withSeed(long newSeed) {
        return new GAConfig(populationSize, crossoverRate, mutationRate, initialSigma, sigmaDecay,
                minSigma, elitism, tournamentSize, maxGenerations, tolerance, newSeed);
    }

    @Override
    public String toString() {
        return String.format(
                "population=%d, crossover=%.2f (uniform), mutation=%.2f (Gaussian, sigma %.1f deg x %.2f per gen), "
                        + "elitism=%d, tournament k=%d, max generations=%d, stop below %.4f, seed=%d",
                populationSize, crossoverRate, mutationRate, initialSigma, sigmaDecay,
                elitism, tournamentSize, maxGenerations, tolerance, seed);
    }
}
