package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teleop RED Turret", group = "Teleop")
public class TeleopRed extends TurretTeleop {

    // 180 = driver on the left side (red), same as your old teleop
    @Override protected double driverForwardDeg() { return 180; }

    // TUNE on a real field: the point inside each red hive to aim at
    @Override protected Pose hiveTop()    { return new Pose(66, 78, 0); }
    @Override protected Pose hiveBottom() { return new Pose(66, 66, 0); }

    @Override protected String logName() { return "teleop_red_turret"; }
}