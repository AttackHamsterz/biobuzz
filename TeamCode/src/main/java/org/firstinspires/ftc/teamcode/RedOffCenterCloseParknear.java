package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedOffCenterOutsideCloseParknear", group = "Auto: Red")
public class RedOffCenterCloseParknear extends BioBuzzAutoOpMode {
    public RedOffCenterCloseParknear() {
        super(RED | OFF_CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_NEAR);
    }
}
