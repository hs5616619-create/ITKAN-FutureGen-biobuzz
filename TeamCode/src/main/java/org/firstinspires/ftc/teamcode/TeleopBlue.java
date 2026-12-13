package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teleop BLUE Turret", group = "Teleop")
public class TeleopBlue extends TurretTeleop {

    // mirror of red: driver on the right side. Change if your blue side is set up differently.
    @Override protected double driverForwardDeg() { return 0; }

    // TUNE on a real field: the point inside each blue hive to aim at
    @Override protected Pose hiveTop()    { return new Pose(78, 78, 0); }
    @Override protected Pose hiveBottom() { return new Pose(78, 66, 0); }

    @Override protected String logName() { return "teleop_blue_turret"; }
}