package robot.ga;

import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/** A group of chromosomes, kept sorted best-first after evaluation. */
public final class Population {

    private final List<Chromosome> members;

    public Population(List<Chromosome> members) {
        this.members = new ArrayList<>(members);
    }

    /** Random start: both angles uniform in [-180, 180]. */
    public static Population random(int size, Random rng) {
        List<Chromosome> list = new ArrayList<>(size);
        for (int i = 0; i < size; i++) {
            list.add(new Chromosome(rng.nextDouble() * 360 - 180, rng.nextDouble() * 360 - 180));
        }
        return new Population(list);
    }

    /** Computes fitness for everyone and sorts best-first. */
    public void evaluate(RobotArm2D arm, Vec2 target) {
        for (Chromosome c : members) c.evaluate(arm, target);
        Collections.sort(members);
    }

    public int size() { return members.size(); }
    public Chromosome get(int i) { return members.get(i); }
    public Chromosome best() { return members.get(0); }

    public double averageFitness() {
        double sum = 0;
        for (Chromosome c : members) sum += c.fitness();
        return sum / members.size();
    }

    /** Tournament selection: pick k at random, return the fittest of them. */
    public Chromosome tournament(int k, Random rng) {
        Chromosome winner = members.get(rng.nextInt(members.size()));
        for (int i = 1; i < k; i++) {
            Chromosome challenger = members.get(rng.nextInt(members.size()));
            if (challenger.fitness() < winner.fitness()) winner = challenger;
        }
        return winner;
    }
}
