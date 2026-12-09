package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedCenterTunnelFarParknear", group = "Auto: Red")
public class RedCenterTunnelFarParknear extends BioBuzzAutoOpMode{
    public RedCenterTunnelFarParknear() {
        super(RED | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VIA_TUNNEL | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}