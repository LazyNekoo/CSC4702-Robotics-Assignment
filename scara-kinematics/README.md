# SCARA Kinematics (CSC4702 Assignment 1)

## Part A: forward kinematics app

Requires JDK 17+ and Maven. JavaFX is downloaded by Maven automatically.

```
mvn javafx:run      # start the FK app
mvn test            # check the matrix FK against the closed-form formulas
```

In IntelliJ/NetBeans, open the folder as a Maven project and run `robot.fk.Launcher`.

## Structure

```
robot/kinematics/  Vec2, TransformMatrix, RobotArm2D   (shared with Part B)
robot/fk/          FKApp (JavaFX UI), ArmCanvas (drawing), Launcher
```

## How FK is computed

```
T01 = link(q1, a1) = | c1 -s1 a1·c1 |     T12 = link(q2, a2) = | c2 -s2 a2·c2 |
                     | s1  c1 a1·s1 |                          | s2  c2 a2·s2 |
                     | 0   0    1   |                          | 0   0    1   |

Joint 2      = T01 · (0, 0, 1)
End-effector = (T01 · T12) · (0, 0, 1)
```

## Worked example for the report (q1 = 45°, q2 = 30°, a1 = 10, a2 = 8)

```
T01 = | 0.7071 -0.7071  7.0711 |    T12 = | 0.8660 -0.5000  6.9282 |
      | 0.7071  0.7071  7.0711 |          | 0.5000  0.8660  4.0000 |
      | 0       0       1      |          | 0       0       1      |

T02 = | 0.2588 -0.9659   9.1416 |
      | 0.9659  0.2588  14.7985 |
      | 0       0        1      |

Joint 2 = (7.0711, 7.0711)    End-effector = (9.1416, 14.7985)
```

## Buttons

- **Draw pose**: draws the entered pose straight away.
- **Play motion**: animates from the home pose (0°, 0°) to the entered pose and traces the end-effector path.
- **Reverse motion**: animates from the pose on screen back to home, retracing the path.

# Part B: inverse kinematics with a genetic algorithm

```
mvnw javafx:run@ik                         # animation: pick a target, watch the GA converge
java -cp target/classes robot.ik.IKRunner --all          # four assignment targets, a1 = a2 = 10
java -cp target/classes robot.ik.IKRunner 12 5           # one target (optional: a1 a2)
java -cp target/classes robot.ik.IKRunner                # asks for a1, a2, x, y
```

`IKRunner` prints `gen | theta1 | theta2 | x | y | error` for every generation and saves
`output/ik_<x>_<y>.csv` (also holds the population's average error, for the convergence graph).
In an IDE run `robot.ik.IKRunner` or `robot.ik.IKLauncher` (animation).

## Structure

```
robot/ga/   GAConfig, Chromosome, Population, GeneticAlgorithm, GenerationResult
robot/ik/   IKRunner (console), IKAnimationApp (JavaFX), ConvergenceChart, IKLauncher
```

## GA design

- Chromosome: `{theta1, theta2}` in degrees, wrapped to [-180, 180].
- Fitness: Euclidean distance between the target and `RobotArm2D.endEffector(theta1, theta2)` (lower is better).
- Selection: tournament, k = 3. Crossover: uniform, rate 0.8. Mutation: Gaussian per gene, rate 0.2,
  sigma 10 degrees x 0.98 per generation (floor 0.0005). Elitism: best 2 survive unchanged.
- Population 100, at most 500 generations, stops when error < 0.001, fixed seed 42.
- Targets outside the reachable ring (|a1 - a2| to a1 + a2 from the base) are rejected before the GA starts.

## Results (a1 = a2 = 10, seed 42)

| Target | Generations | theta1 | theta2 | End-effector | Error |
|---|---|---|---|---|---|
| (12, 5) | 91 | -26.8350 | 98.9094 | (12.0009, 5.0003) | 0.00098 |
| (-8, 10) | 54 | 78.4718 | 100.3722 | (-7.9995, 10.0000) | 0.00054 |
| (5, -14) | 76 | -28.3604 | -83.9740 | (4.9996, -14.0000) | 0.00036 |
| (19.5, 0) | 101 | -12.8382 | 25.6767 | (19.5000, 0.0000) | 0.00005 |

All four are well under the required 0.01. Sample screenshots are in `output/screenshots/`.
