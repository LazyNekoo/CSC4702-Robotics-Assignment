package robot.ga;

import robot.kinematics.Vec2;

/** What the best chromosome looked like at the end of one generation. */
public record GenerationResult(
        int generation,
        double theta1,
        double theta2,
        Vec2 endEffector,
        double error,
        double averageError) {

    public static String csvHeader() {
        return "generation,theta1_deg,theta2_deg,x,y,error,average_error";
    }

    public String toCsvRow() {
        return String.format("%d,%.6f,%.6f,%.6f,%.6f,%.8f,%.6f",
                generation, theta1, theta2, endEffector.x(), endEffector.y(), error, averageError);
    }
}
