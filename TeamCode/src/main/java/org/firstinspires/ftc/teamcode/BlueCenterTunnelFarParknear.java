package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueCenterTunnelFarParknear", group = "Auto: Blue")
public class BlueCenterTunnelFarParknear extends BioBuzzAutoOpMode{
    public BlueCenterTunnelFarParknear() {
        super(BLUE | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VIA_TUNNEL | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_NEAR);
    }
}
