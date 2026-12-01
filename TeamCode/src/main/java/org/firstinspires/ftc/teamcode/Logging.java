package org.firstinspires.ftc.teamcode;

/**
 * On/off switch for the per-loop CSV logs written during real driving:
 *   launch_*.csv  (LaunchLog, every op mode with a Launcher) in /sdcard/FIRST/launchlogs
 *   auto_*.csv    (RunLog from AutoOpMode)                    in /sdcard/FIRST/pedrologs
 * Set ON = false to skip both. The Pedro tuning tests (line, point, curve, interp) always log,
 * since the log is the point of running them.
 */
public final class Logging {
    public static final boolean ON = false;

    private Logging() {
    }
}
