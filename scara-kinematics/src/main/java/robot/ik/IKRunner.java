package robot.ik;

import robot.ga.GAConfig;
import robot.ga.GeneticAlgorithm;
import robot.ga.GenerationResult;
import robot.kinematics.RobotArm2D;
import robot.kinematics.Vec2;

import java.io.IOException;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Scanner;

/**
 * Part B console program: input a target (x, y), run the GA, and print the joint angles
 * and end-effector position found in EVERY generation. Each run is also saved to output/*.csv.
 *
 * Usage:
 *   (no args)               asks for x, y (and arm lengths)
 *   x y [a1 a2]             runs one target
 *   --all [a1 a2]           runs the four assignment test targets
 */
public final class IKRunner {

    private static final double[][] TEST_TARGETS = {{12, 5}, {-8, 10}, {5, -14}, {19.5, 0}};
    private static final Path OUTPUT_DIR = Path.of("output");

    private IKRunner() { }

    public static void main(String[] args) throws IOException {
        Locale.setDefault(Locale.US);
        GAConfig config = GAConfig.defaults();
        System.out.println("GA parameters: " + config);

        if (args.length >= 1 && args[0].equals("--all")) {
            double a1 = args.length >= 3 ? Double.parseDouble(args[1]) : 10;
            double a2 = args.length >= 3 ? Double.parseDouble(args[2]) : 10;
            runAll(new RobotArm2D(a1, a2), config);
        } else if (args.length >= 2) {
            double a1 = args.length >= 4 ? Double.parseDouble(args[2]) : 10;
            double a2 = args.length >= 4 ? Double.parseDouble(args[3]) : 10;
            runOne(new RobotArm2D(a1, a2), new Vec2(Double.parseDouble(args[0]), Double.parseDouble(args[1])), config, true);
        } else {
            interactive(config);
        }
    }

    private static void interactive(GAConfig config) throws IOException {
        Scanner in = new Scanner(System.in);
        double a1 = ask(in, "Arm length a1 [10]: ", 10);
        double a2 = ask(in, "Arm length a2 [10]: ", 10);
        RobotArm2D arm = new RobotArm2D(a1, a2);
        System.out.printf("Reachable: %.4f to %.4f units from the base.%n", arm.minReach(), arm.maxReach());
        double x = ask(in, "Target x: ", Double.NaN);
        double y = ask(in, "Target y: ", Double.NaN);
        runOne(arm, new Vec2(x, y), config, true);
    }

    private static double ask(Scanner in, String prompt, double fallback) {
        while (true) {
            System.out.print(prompt);
            if (!in.hasNextLine()) {
                if (Double.isNaN(fallback)) throw new IllegalStateException("No input");
                return fallback;
            }
            String line = in.nextLine().trim();
            if (line.isEmpty() && !Double.isNaN(fallback)) return fallback;
            try {
                return Double.parseDouble(line);
            } catch (NumberFormatException e) {
                System.out.println("Please enter a number.");
            }
        }
    }

    private static void runAll(RobotArm2D arm, GAConfig config) throws IOException {
        List<String> summary = new ArrayList<>();
        for (double[] t : TEST_TARGETS) {
            summary.add(runOne(arm, new Vec2(t[0], t[1]), config, false));
        }
        System.out.println();
        System.out.println("=== Summary (a1 = " + arm.getA1() + ", a2 = " + arm.getA2() + ") ===");
        System.out.printf("%-14s %6s %10s %10s %-20s %12s %s%n",
                "target", "gens", "theta1", "theta2", "end-effector", "error", "< 0.01");
        summary.forEach(System.out::println);
    }

    /** Runs one target, prints every generation, saves the CSV, and returns a one-line summary. */
    static String runOne(RobotArm2D arm, Vec2 target, GAConfig config, boolean printEveryGeneration) throws IOException {
        System.out.println();
        System.out.println("=== Target " + target + "  (a1 = " + arm.getA1() + ", a2 = " + arm.getA2() + ") ===");
        System.out.printf("%5s | %10s | %10s | %10s | %10s | %12s%n", "gen", "theta1", "theta2", "x", "y", "error");

        GeneticAlgorithm ga = new GeneticAlgorithm(arm, config);
        List<GenerationResult> history;
        try {
            history = ga.run(target, r -> System.out.printf("%5d | %10.4f | %10.4f | %10.4f | %10.4f | %12.8f%n",
                    r.generation(), r.theta1(), r.theta2(), r.endEffector().x(), r.endEffector().y(), r.error()));
        } catch (IllegalArgumentException e) {
            System.out.println("Cannot solve: " + e.getMessage());
            return String.format("%-14s unreachable", target);
        }

        GenerationResult last = history.get(history.size() - 1);
        Path csv = saveCsv(target, history);
        System.out.printf("Result: theta1 = %.4f deg, theta2 = %.4f deg, end-effector %s, error = %.8f (%s)%n",
                last.theta1(), last.theta2(), last.endEffector(), last.error(),
                last.error() < 0.01 ? "within 0.01" : "NOT within 0.01");
        System.out.println("Saved " + csv);

        return String.format("%-14s %6d %10.4f %10.4f %-20s %12.8f %s", target, last.generation(),
                last.theta1(), last.theta2(), last.endEffector(), last.error(), last.error() < 0.01 ? "yes" : "NO");
    }

    private static Path saveCsv(Vec2 target, List<GenerationResult> history) throws IOException {
        Files.createDirectories(OUTPUT_DIR);
        Path file = OUTPUT_DIR.resolve(String.format(Locale.US, "ik_%s_%s.csv", clean(target.x()), clean(target.y())));
        try (PrintWriter w = new PrintWriter(Files.newBufferedWriter(file, StandardCharsets.UTF_8))) {
            w.println(GenerationResult.csvHeader());
            history.forEach(r -> w.println(r.toCsvRow()));
        }
        return file;
    }

    private static String clean(double v) {
        return (v == Math.rint(v)) ? String.valueOf((long) v) : String.valueOf(v);
    }
}
