package robot.fk;

/**
 * Entry point for running from an IDE without a module-info.java.
 * (Running FKApp.main directly on the classpath can fail with
 * "JavaFX runtime components are missing"; starting through this class avoids that.)
 */
public class Launcher {
    public static void main(String[] args) {
        FKApp.main(args);
    }
}
