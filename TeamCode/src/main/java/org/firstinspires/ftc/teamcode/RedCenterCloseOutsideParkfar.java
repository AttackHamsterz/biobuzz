package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "RedCenterCloseOutsideParkfar", group = "Auto: Red")
public class RedCenterCloseOutsideParkfar extends BioBuzzAutoOpMode{
    public RedCenterCloseOutsideParkfar() {
        super(RED | CENTER_START | NON_FLOWER_SHOOT | VISIT_CLOSE_FLOWER | VIA_OUTSIDE  | PARK_FAR);
    }
}
