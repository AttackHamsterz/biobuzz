package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedFlowerCenterFarParkfar", group = "Auto: Red")
public class RedFlowerCenterFarParkfar extends BioBuzzFlowerAutoOpMode{
    public RedFlowerCenterFarParkfar() {
        super(RED | CENTER_START | FLOWER_SHOOT | DISABLE_BLOCK | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_FAR);
    }
}