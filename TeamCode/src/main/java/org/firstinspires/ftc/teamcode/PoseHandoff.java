package org.firstinspires.ftc.teamcode;

/*
 * Passes the robot's pose from auton to teleop. Static fields live as long as the Robot
 * Controller app, so a teleop started right after auton can read what auton wrote.
 * NaN = no auton since the app started (or teleop already used it).
 * Auton must WRITE these every loop (Meet2AutonV2 does). Pedro units: inches and radians.
 */
public class PoseHandoff {
    public static double x = Double.NaN;            // Pedro field x at the end of auton (inches)
    public static double y = Double.NaN;            // Pedro field y at the end of auton (inches)
    public static double headingRad = Double.NaN;   // Pedro field heading at the end of auton
}
