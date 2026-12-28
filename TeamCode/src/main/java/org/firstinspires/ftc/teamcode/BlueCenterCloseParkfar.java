package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BlueCenterCloseParkfar", group = "Auto: Blue")
public class BlueCenterCloseParkfar extends BioBuzzAutoOpMode {
    public BlueCenterCloseParkfar() {
        super(BLUE | CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_FAR);
    }
}

