package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

/** Persistent Red/Blue choice shared by TeleOp and future autonomous OpModes. */
public final class AllianceSelection {
    public enum Alliance { RED, BLUE }

    private static final String PREFERENCES_NAME = "biobuzz_robot_settings";
    private static final String ALLIANCE_KEY = "alliance";

    private AllianceSelection() { }

    /** Returns the saved alliance, defaulting to Blue until a selection has been saved. */
    public static Alliance load(Context context) {
        SharedPreferences preferences = context.getSharedPreferences(
                PREFERENCES_NAME, Context.MODE_PRIVATE);
        String stored = preferences.getString(ALLIANCE_KEY, Alliance.BLUE.name());
        try {
            return Alliance.valueOf(stored);
        } catch (IllegalArgumentException | NullPointerException ignored) {
            return Alliance.BLUE;
        }
    }

    /** Persists the choice across OpMode restarts, Robot Controller restarts, and power cycles. */
    public static boolean save(Context context, Alliance alliance) {
        SharedPreferences preferences = context.getSharedPreferences(
                PREFERENCES_NAME, Context.MODE_PRIVATE);
        return preferences.edit().putString(ALLIANCE_KEY, alliance.name()).commit();
    }
}
