package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/*
 * Passes the robot's pose from auton to teleop.
 */
public class PoseHandoff {
    public static double x = Double.NaN;            // Pedro field x at the end of auton (inches)
    public static double y = Double.NaN;            // Pedro field y at the end of auton (inches)
    public static double headingRad = Double.NaN;   // Pedro field heading at the end of auton

    // Skips (0, 0, 0): when auton is stopped, the last Pinpoint read can come back as all zeros
    // and would overwrite the real pose. A real pose is never exactly (0, 0, 0).
    public static void save(Pose p) {
        if (p.x() == 0 && p.y() == 0 && p.heading() == 0) return;
        x = p.x();
        y = p.y();
        headingRad = p.heading();
    }
}
