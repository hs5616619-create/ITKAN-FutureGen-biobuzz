
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "HamzaRed", group = "Teleop")
public class HamzaRed extends Hamza {

    @Override
    protected boolean isBlueAlliance() {
        return false;
    }
}
