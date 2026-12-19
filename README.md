# CSC4702 Robotics Assignment 1: SCARA forward and inverse kinematics

UPM, CSC4702 Robotic System Development, Semester I 2026/2027 (Group 2).

- **Part A:** forward kinematics of a 2-link SCARA arm with homogeneous transformation matrices (JavaFX app).
- **Part B:** inverse kinematics solved with a genetic algorithm (console program and JavaFX animation).

All kinematics and GA code is our own Java. JavaFX is used only for display.

## What you need to install

| Tool | Version | Check with |
|---|---|---|
| JDK (Java Development Kit) | 17 or newer (21 recommended) | `java -version` |
| Git | any recent version | `git --version` |

You do **not** need to install Maven or JavaFX. The project includes the Maven Wrapper (`mvnw`),
which downloads Maven and JavaFX the first time you run it. An internet connection is needed for that first run.

Get a JDK from https://adoptium.net (choose "Temurin", version 21) and tick the option that adds Java to PATH.
After installing, close and reopen your terminal so `java -version` works.

## Install the project

```
git clone https://github.com/LazyNekoo/CSC4702-Robotics-Assignment.git
cd CSC4702-Robotics-Assignment/scara-kinematics
```

The repository is private, so you must be added as a collaborator and be logged in to GitHub
(Git for Windows asks you to sign in through the browser the first time).

Run all commands below from the `scara-kinematics` folder.

## Run it

| What | Command |
|---|---|
| Check everything works (8 tests) | `./mvnw test` |
| Part A: forward kinematics app | `./mvnw javafx:run` |
| Part B: inverse kinematics animation | `./mvnw javafx:run@ik` |
| Part B: console, the four test targets | `./mvnw compile` then `java -cp target/classes robot.ik.IKRunner --all` |
| Part B: console, one target | `java -cp target/classes robot.ik.IKRunner 12 5` |

On Windows PowerShell or Command Prompt, use `.\mvnw` or `mvnw` instead of `./mvnw`.

The first run takes a minute or two while dependencies download. After that it starts in seconds.
Console runs save one CSV per target in `scara-kinematics/output/`.

## Using VS Code or an IDE

Open the `scara-kinematics` folder as a Maven project. Run `robot.fk.Launcher` for Part A,
`robot.ik.IKLauncher` for the Part B animation, or `robot.ik.IKRunner` for the console program.
Use the launcher classes rather than the `*App` classes, otherwise JavaFX may fail with
"JavaFX runtime components are missing".

## Troubleshooting

- **`java` is not recognised:** install the JDK and reopen the terminal.
- **`./mvnw` permission denied (macOS/Linux):** run `chmod +x mvnw` once.
- **Unsupported class file version / release 17 not supported:** your JDK is older than 17. Install a newer one.
- **No window appears:** wait for the download to finish; a window titled "SCARA ..." opens when it is ready.

## More detail

See [scara-kinematics/README.md](scara-kinematics/README.md) for the FK matrices, the worked example,
the GA design and the results table.
