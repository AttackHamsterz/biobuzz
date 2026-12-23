package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedCenterOutsideCloseParkfar", group = "Auto: Red")
public class RedCenterCloseParkfar extends BioBuzzAutoOpMode {
    public RedCenterCloseParkfar() {
        super(RED | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_FAR);
    }
}

