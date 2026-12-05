package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
public class QUAL13_TECHNOGOATS_9224 {
    @Autonomous(name = "Qual 13-TECHNOGOATS-9224", group = "Auto: Blue")
    public class BlueOffCenterCloseParkfar extends BioBuzzAutoOpMode {
        public BlueOffCenterCloseParkfar() {
            super(BLUE | OFF_CENTER_START | NON_FLOWER_SHOOT | DISABLE_BLOCK | VISIT_CLOSE_FLOWER | VIA_OUTSIDE | FLOWER_SHOOT | PARK_FAR);
        }
    }
}
