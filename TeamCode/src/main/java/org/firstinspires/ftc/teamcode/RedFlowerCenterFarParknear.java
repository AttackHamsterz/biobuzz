package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedFlowerCenterFarParknear", group = "Auto: Red")
public class RedFlowerCenterFarParknear extends BioBuzzFlowerAutoOpMode{
    public RedFlowerCenterFarParknear() {
        super(RED | CENTER_START | FLOWER_SHOOT | DISABLE_BLOCK | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}