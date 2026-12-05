package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

public class QUAL3_FTCIRONCLAD_32055 {
    @Autonomous(name = "QUAL3_FTCIRONCLAD_32055", group = "Auto: Red")
    public class RedCenterTunnelFarParkfar extends BioBuzzAutoOpMode{
        public RedCenterTunnelFarParkfar() {
            super(RED | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VIA_TUNNEL | VISIT_FAR_FLOWER | FLOWER_SHOOT | PARK_FAR);
        }
    }
}
