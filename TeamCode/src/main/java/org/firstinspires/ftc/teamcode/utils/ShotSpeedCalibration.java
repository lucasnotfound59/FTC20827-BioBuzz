package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;

/** Linear interpolation of measured CELL distance and flywheel speed. */
@Configurable
public final class ShotSpeedCalibration {
    public static volatile boolean ENABLED = true;
    // Enter measured CELL-distance-in:ticksPerSecond pairs separated by commas. Points must be
    // strictly increasing in distance; do not leave a trailing comma (it invalidates the list).
    // Disabled until re-measured: the 15 in and 58.8 in values were taken from the old curve over
    // distance to the field centre, not to the CELL. With fewer than two points the flywheel
    // uses the fixed Shooter.SHOOT_VELOCITY.
    // public static volatile String POINTS = "15: 1380, 43.1: 1450, 58.8: 1490";
    public static volatile String POINTS = "";

    private static String parsedPoints;
    private static NavigableMap<Double, Double> speeds = new TreeMap<>();

    private ShotSpeedCalibration() {
    }

    public static double distanceToCell(Pose robot, Pose cell) {
        return robot == null || cell == null ? Double.NaN
                : Math.hypot(cell.x() - robot.x(), cell.y() - robot.y());
    }

    public static double targetVelocity(double distance) {
        updatePoints();
        if (!ENABLED || speeds.size() < 2 || !Double.isFinite(distance)) {
            return Shooter.SHOOT_VELOCITY;
        }
        Map.Entry<Double, Double> lower = speeds.floorEntry(distance);
        Map.Entry<Double, Double> upper = speeds.ceilingEntry(distance);
        if (lower == null) {
            return upper.getValue();
        }
        if (upper == null || lower.getKey().equals(upper.getKey())) {
            return lower.getValue();
        }
        double fraction = (distance - lower.getKey()) / (upper.getKey() - lower.getKey());
        return lower.getValue() + fraction * (upper.getValue() - lower.getValue());
    }

    public static String status(double distance) {
        updatePoints();
        if (!ENABLED) {
            return "Fixed speed";
        }
        if (speeds.size() < 2) {
            return "Need at least two valid points; using fixed speed";
        }
        if (!Double.isFinite(distance)) {
            return "Distance unavailable; using fixed speed";
        }
        return "Distance calibration";
    }

    private static void updatePoints() {
        String points = POINTS;
        if (points.equals(parsedPoints)) {
            return;
        }
        speeds = parsePoints(points);
        parsedPoints = points;
    }

    private static NavigableMap<Double, Double> parsePoints(String points) {
        NavigableMap<Double, Double> result = new TreeMap<>();
        for (String point : points.split(",", -1)) {
            String[] pair = point.split(":", -1);
            if (pair.length != 2) {
                return new TreeMap<>();
            }
            try {
                double distance = Double.parseDouble(pair[0]);
                double velocity = Double.parseDouble(pair[1]);
                if (!Double.isFinite(distance) || distance <= 0.0
                        || !Double.isFinite(velocity) || velocity <= 0.0
                        || result.putIfAbsent(distance, velocity) != null) {
                    return new TreeMap<>();
                }
            } catch (NumberFormatException invalidPoint) {
                return new TreeMap<>();
            }
        }
        return result;
    }
}
