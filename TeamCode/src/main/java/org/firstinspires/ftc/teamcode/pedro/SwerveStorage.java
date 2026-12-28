package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONObject;

import java.io.File;

public class SwerveStorage {
    private static final String CAL_FILE_NAME = "swerve_cal.json";
    private static final String STATE_FILE_NAME = "swerve_state.json";

    public static void saveZeroes(double flz, double frz, double blz, double brz){
        try{
            JSONObject json = new JSONObject();
            json.put("frontLeftZero", flz);
            json.put("frontRightZero", frz);
            json.put("backLeftZero", blz);
            json.put("backRightZero", brz);

            File file = AppUtil.getInstance().getSettingsFile(CAL_FILE_NAME);
            ReadWriteFile.writeFile(file, json.toString());
        }catch(Exception ignored){
        }
    }

    public static void saveState(double fla, double fra, double bla, double bra){
        try{
            JSONObject json = new JSONObject();
            json.put("frontLeftAngle", fla);
            json.put("frontRightAngle", fra);
            json.put("backLeftAngle", bla);
            json.put("backRightAngle", bra);

            File file = AppUtil.getInstance().getSettingsFile(STATE_FILE_NAME);
            ReadWriteFile.writeFile(file, json.toString());
        }catch(Exception ignored){
        }
    }

    public static double[] loadZeroes(){
        File file = AppUtil.getInstance().getSettingsFile(CAL_FILE_NAME);

        if (!file.exists()) {
            return new double[]{
                    Constants.FRONT_LEFT_ZERO,
                    Constants.FRONT_RIGHT_ZERO,
                    Constants.BACK_LEFT_ZERO,
                    Constants.BACK_RIGHT_ZERO};
        }

        try {
            String content = ReadWriteFile.readFile(file).trim();
            JSONObject json = new JSONObject(content);

            double flz = json.getDouble("frontLeftZero");
            double frz = json.getDouble("frontRightZero");
            double blz = json.getDouble("backLeftZero");
            double brz = json.getDouble("backRightZero");

            return new double[]{flz, frz, blz, brz};
        } catch (Exception e) {
            return new double[]{
                    Constants.FRONT_LEFT_ZERO,
                    Constants.FRONT_RIGHT_ZERO,
                    Constants.BACK_LEFT_ZERO,
                    Constants.BACK_RIGHT_ZERO};
        }
    }
}
