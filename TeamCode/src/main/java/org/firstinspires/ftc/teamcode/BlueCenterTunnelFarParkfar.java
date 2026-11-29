package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Autonomous(name = "BlueCenterTunnelFarParkfar", group = "Auto: Blue")
public class BlueCenterTunnelFarParkfar extends BioBuzzAutoOpMode{
    public BlueCenterTunnelFarParkfar() {
        super(BLUE | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VIA_TUNNEL | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_FAR);
    }
}
