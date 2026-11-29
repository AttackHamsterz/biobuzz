package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedCenterTunnelFarParkfar", group = "Auto: Red")
public class RedCenterTunnelFarParkfar extends BioBuzzAutoOpMode{
    public RedCenterTunnelFarParkfar() {
        super(RED | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VIA_TUNNEL | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_FAR);
    }
}