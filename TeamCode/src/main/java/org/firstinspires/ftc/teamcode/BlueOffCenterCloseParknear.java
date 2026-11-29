package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueOffCenterOutsideCloseParknear", group = "Auto: Blue")
public class BlueOffCenterCloseParknear extends BioBuzzAutoOpMode {
    public BlueOffCenterCloseParknear() {
        super(BLUE | OFF_CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_NEAR);
    }
}

