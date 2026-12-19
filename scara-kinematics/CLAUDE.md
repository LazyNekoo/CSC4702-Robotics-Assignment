# Project context: CSC4702 Assignment 1 (Forward and Inverse Kinematics)

UPM, CSC4702 Robotic System Development, Semester I 2026/2027 (Group 2).
Due: Friday 1 Jan 2027, submitted via PutraBlast (source code + report + demo video).
Group of 6: 2 on code, 2 on report, 2 on video. Luqman is writing the source code.

## Assignment requirements (from the brief)

**Part A: Forward kinematics (DONE, built and run, screenshot matches the worked example)**
- JavaFX program: user enters q1, q2 (rotation angles) and a1, a2 (arm lengths) of a 2-D SCARA arm.
- Draw the arm pose. "Reverse the motion" (interpreted as: animate home -> pose, then play back pose -> home).
- Joint 2 and end-effector positions must come from homogeneous transformation matrices
  (T_0^2 = T_0^1 · T_1^2). Joint 1 is fixed at the origin.
- A UML diagram is required (the report team draws it from the final classes).

**Part B: Inverse kinematics with a genetic algorithm (DONE: GA, IKRunner, JavaFX animation; see README)**
1. GA in Java searches for θ1, θ2 minimising error between the target and the FK position.
2. Fitness = Euclidean distance between target and computed position.
3. Standard operators: selection (roulette or tournament), crossover (single-point or uniform),
   mutation (random perturbation of joint angles).
4. OOP classes such as GeneticAlgorithm and a 2D robot arm class
   (Java names can't start with a digit, so the arm class is RobotArm2D).
5. One class to input a target (x, y), run the GA, and output the joint angles found in EACH
   generation and the corresponding end-effector position.
6. Test at least 3 target positions with error < 0.01 units.
7. Report explains GA parameter choices and convergence behaviour, with screenshots for all test points.
8. Optional: JavaFX animation of intermediate arm poses per generation.

**Hard rule:** all FK/IK calculations must be our own Java code. No built-in kinematics or IK
solvers (RoboDK, CoppeliaSim, Webots, MATLAB Robotics Toolbox, ROS MoveIt). Breaking this = zero marks
for that part. JavaFX may be used for display/animation only.

**Report must show:** FK matrices + multiplication steps + one manual calculation vs program output;
GA chromosome, fitness, operators and parameters (population size, crossover rate, mutation rate,
generations); for each target: joint angles found, FK end-effector position, final error.
UML diagram and output screenshots must be included.

## Current code (Maven, Java 17+, JavaFX 21)

```
src/main/java/robot/kinematics/  Vec2, TransformMatrix, RobotArm2D   <- shared core, Part B must reuse
src/main/java/robot/fk/          FKApp (JavaFX UI), ArmCanvas (drawing), Launcher (IDE entry point)
src/main/resources/robot/fk/     styles.css
src/test/java/robot/kinematics/  RobotArm2DTest (matrix FK vs closed form)
```

- Run: `mvn javafx:run`, or run `robot.fk.Launcher` from the IDE (Luqman uses VS Code).
- Test: `mvn test`
- The kinematics core was compiled and verified (q1=45°, q2=30°, a1=10, a2=8 -> end-effector
  (9.1416, 14.7985), matches closed form). The JavaFX UI was written without being able to
  compile it, so the first job is to build and run it and fix anything that breaks.
- Matrix multiplication is written out explicitly on purpose, because the report must show the steps.
  The closed-form x = a1·cos q1 + a2·cos(q1+q2) is used ONLY in the unit test.
- UI style: "drafting table" palette (paper #F3F5F2, ink #2B333B, link 1 steel #33658A,
  link 2 ochre #B7791F, end-effector #A23B3B). Monospace only for the matrix readouts.

## Status (19 Dec 2026)
- Part B is implemented as planned below. All 4 test targets converge to error < 0.001 (54-101 generations).
- Maven is not on PATH on this machine: use `./mvnw` (wrapper added to the project) or a Maven at ~/tools/apache-maven-3.9.9.
- Animation: `./mvnw javafx:run@ik`. Console: `java -cp target/classes robot.ik.IKRunner --all` (CSVs go to output/).
- UI pass (impeccable-style refinement): muted grey darkened to #56616A for 4.5:1 contrast; target marker and
  convergence chart added; palette otherwise unchanged. Still to do: capture the 4 IK screenshots from the animation
  app (preset buttons) and the manual-calculation check for the report.

## Agreed plan for Part B (as implemented)

- Package `robot.ga`: Chromosome, Population, GeneticAlgorithm, GAConfig, GenerationResult.
  Package `robot.ik`: IKRunner (console input of target, prints every generation), optional IKAnimationApp.
- Chromosome: double[] {θ1, θ2} in degrees, range [-180, 180].
- Fitness: Euclidean distance (lower is better), computed through RobotArm2D.endEffector.
- Tournament selection (k = 3); uniform crossover, rate 0.8; Gaussian mutation, rate 0.2,
  σ starts ~10° and shrinks each generation; elitism of the best 1-2.
- Stop at error < 0.001 (safety margin under 0.01) or 500 generations. Fixed random seed for reproducible screenshots.
- Reject unreachable targets first (distance > a1 + a2 or < |a1 - a2|).
- Per-generation output: gen | θ1 | θ2 | x | y | error, also saved to CSV (for the convergence graph and animation).
- Test targets with a1 = a2 = 10: (12, 5), (-8, 10), (5, -14), (19.5, 0).

## Hand-off to teammates at code freeze (27 Dec)
Screenshots of FK and every GA test, the CSVs, and final class names/relationships for the UML class diagram.
