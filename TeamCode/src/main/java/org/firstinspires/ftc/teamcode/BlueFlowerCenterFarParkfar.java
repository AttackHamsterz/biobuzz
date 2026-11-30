package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueFlowerCenterFarParkfar", group = "Auto: Blue")
public class BlueFlowerCenterFarParkfar extends BioBuzzFlowerAutoOpMode{
    public BlueFlowerCenterFarParkfar() {
        super(BLUE | CENTER_START | FLOWER_SHOOT | DISABLE_BLOCK | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_FAR);
    }
}