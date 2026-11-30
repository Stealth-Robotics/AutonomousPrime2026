package org.firstinspires.ftc.teamcode.util;

/**
 * Class that uses low-pass filters to remove noise from limelight readings
 */
public class FilteredPose3D {
    private Pose3D previous;

    private final double alpha;
    private int readings = 0;

    public FilteredPose3D(double alpha) {
        this.alpha = alpha;
        previous = new Pose3D();
    }

    public void update(Pose3D newValue) {
        if (readings == 0) {
            previous = newValue;
            readings++;
            return;
        }

        previous = new Pose3D(
            previous.x() * (1 - alpha) + newValue.x() * alpha,
            previous.y() * (1 - alpha) + newValue.y() * alpha,
            previous.z() * (1 - alpha) + newValue.z() * alpha,
            previous.heading() * (1 - alpha) + newValue.heading() * alpha
        );
        readings++;
    }

    public Pose3D get() {
        return previous;
    }

    public int numReadings() {
        return readings;
    }

    // Prepares FilteredPose3D to be reset
    public void clear() {
        readings = 0;
    }
}
