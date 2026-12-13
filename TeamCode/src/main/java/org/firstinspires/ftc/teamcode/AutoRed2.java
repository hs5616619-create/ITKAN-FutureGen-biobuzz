package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto RED Turret 2", group = "Autonomous")
public class AutoRed2 extends TurretAuto2 {
    @Override protected boolean blue() { return false; }
}