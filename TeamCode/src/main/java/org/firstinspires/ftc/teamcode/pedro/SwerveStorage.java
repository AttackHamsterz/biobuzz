package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONObject;

import java.io.File;
import java.util.Arrays;

public class SwerveStorage {
    private static final String CAL_FILE_NAME = "swerve_cal.json";
    private static final String STATE_FILE_NAME = "swerve_state.json";

    /**
     * Saves the pod zero voltages on the hub. They take effect at the next INIT.
     * The Constants.java zeroes are saved with them: if someone later deploys different constants,
     * the saved zeroes are ignored and the new constants win.
     * @return true if the zeroes were written and read back correctly
     */
    public static boolean saveZeroes(double flz, double frz, double blz, double brz){
        try{
            JSONObject json = new JSONObject();
            json.put("frontLeftZero", flz);
            json.put("frontRightZero", frz);
            json.put("backLeftZero", blz);
            json.put("backRightZero", brz);
            json.put("replacedConstants", Arrays.toString(constantZeroes()));

            File file = AppUtil.getInstance().getSettingsFile(CAL_FILE_NAME);
            ReadWriteFile.writeFile(file, json.toString());
        }catch(Exception e){
            return false;
        }
        // writeFile() only logs its errors, so read the file back to be sure
        return Arrays.equals(savedZeroes(), new double[]{flz, frz, blz, brz});
    }

    /** Deletes the saved zeroes, so the next INIT uses Constants.java. @return true if none are left */
    public static boolean clearZeroes(){
        File file = AppUtil.getInstance().getSettingsFile(CAL_FILE_NAME);
        return !file.exists() || file.delete();
    }

    /** Saves the wheel angles (radians, from getAngle()) when an op mode stops. See HamSwerve.restoreAngles() */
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

    /** @return the saved wheel angles (FL, FR, BL, BR, radians), or null if missing or unreadable */
    public static double[] loadState(){
        File file = AppUtil.getInstance().getSettingsFile(STATE_FILE_NAME);
        if (!file.exists())
            return null;

        try {
            JSONObject json = new JSONObject(ReadWriteFile.readFile(file).trim());
            return new double[]{
                    json.getDouble("frontLeftAngle"),
                    json.getDouble("frontRightAngle"),
                    json.getDouble("backLeftAngle"),
                    json.getDouble("backRightAngle")};
        } catch (Exception e) {
            return null;
        }
    }

    /** Deletes the saved state, so the next INIT uses Constants.java. @return true if none are left */
    public static boolean clearState(){
        File file = AppUtil.getInstance().getSettingsFile(STATE_FILE_NAME);
        return !file.exists() || file.delete();
    }

    /** Where a pod sits in the FL, FR, BL, BR arrays, by its hardware name. -1 if unknown. */
    public static int podIndex(String podName){
        return Arrays.asList("frontLeft", "frontRight", "backLeft", "backRight").indexOf(podName);
    }

    /** The zeroes to use (FL, FR, BL, BR): saved on the hub if valid, otherwise Constants.java */
    public static double[] loadZeroes(){
        double[] saved = savedZeroes();
        return saved != null ? saved : constantZeroes();
    }

    /** The zero to use for one pod, by its hardware name. Unknown names get the fallback. */
    public static double loadZero(String podName, double fallback){
        int i = podIndex(podName);
        return i < 0 ? fallback : loadZeroes()[i];
    }

    /** Where the zeroes come from, for the Driver Station */
    public static String zeroSource(){
        return savedZeroes() != null ? "saved on hub" : "Constants.java";
    }

    private static double[] constantZeroes(){
        return new double[]{
                Constants.FRONT_LEFT_ZERO,
                Constants.FRONT_RIGHT_ZERO,
                Constants.BACK_LEFT_ZERO,
                Constants.BACK_RIGHT_ZERO};
    }

    /** @return the zeroes on the hub, or null if missing, unreadable or older than the constants */
    private static double[] savedZeroes(){
        File file = AppUtil.getInstance().getSettingsFile(CAL_FILE_NAME);
        if (!file.exists())
            return null;

        try {
            String content = ReadWriteFile.readFile(file).trim();
            JSONObject json = new JSONObject(content);
            if (!json.getString("replacedConstants").equals(Arrays.toString(constantZeroes()))) {
                // Delete it, or it would come back to life if the old constants were deployed again
                file.delete();
                return null;
            }

            double flz = json.getDouble("frontLeftZero");
            double frz = json.getDouble("frontRightZero");
            double blz = json.getDouble("backLeftZero");
            double brz = json.getDouble("backRightZero");

            return new double[]{flz, frz, blz, brz};
        } catch (Exception e) {
            return null;
        }
    }
}
