
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "HamzaBlue", group = "Teleop")
public class HamzaBlue extends Hamza {

    @Override
    protected boolean isBlueAlliance() {
        return true;
    }
}
