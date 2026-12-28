package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueFlowerCenterFarParknear", group = "Auto: Blue")
public class BlueFlowerCenterFarParknear extends BioBuzzFlowerAutoOpMode{
    public BlueFlowerCenterFarParknear() {
        super(BLUE | CENTER_START | FLOWER_SHOOT | DISABLE_BLOCK | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}