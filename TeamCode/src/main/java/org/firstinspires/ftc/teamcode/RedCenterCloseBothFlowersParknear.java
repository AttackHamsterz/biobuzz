package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedCenterCloseBothFlowersParknear", group = "Auto: Red")
public class RedCenterCloseBothFlowersParknear extends BioBuzzAutoOpMode {
    public RedCenterCloseBothFlowersParknear() {
        super(RED | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_TUNNEL | FLOWER_SHOOT | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}

