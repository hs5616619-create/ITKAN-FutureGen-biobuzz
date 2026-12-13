package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto RED Turret", group = "Autonomous")
public class AutoRed extends TurretAuto {
    @Override protected boolean blue() { return false; }
}