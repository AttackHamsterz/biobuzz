package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueCenterCloseBothFlowersParknear", group = "Auto: Blue")
public class BlueCenterCloseBothFlowersParknear extends BioBuzzAutoOpMode {
    public BlueCenterCloseBothFlowersParknear() {
        super(BLUE | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_TUNNEL | FLOWER_SHOOT | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}

