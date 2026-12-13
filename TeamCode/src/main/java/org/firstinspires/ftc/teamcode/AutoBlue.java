package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto BLUE Turret", group = "Autonomous")
public class AutoBlue extends TurretAuto {
    @Override protected boolean blue() { return true; }
}