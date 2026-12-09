package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueCenterOutsideCloseParknear", group = "Auto: Blue")
public class BlueCenterCloseParknear extends BioBuzzAutoOpMode {
    public BlueCenterCloseParknear() {
        super(BLUE | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_NEAR);
    }
}

