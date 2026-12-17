package no.mappedchristmas.mapper;

import android.content.Context;
import android.content.SharedPreferences;

import java.util.Locale;

/** What the user set up on the first screen; remembered in SharedPreferences ("setup"). */
final class Settings {
    static final String PREFS = "setup";
    /**
     * WiFi passwords the user typed for the controller, per network name. Plain app-private
     * preferences: it is the user's own home network on their own phone, and the same password
     * is readable on the controller anyway; the Keystore would add nothing worth the complexity.
     */
    private static final String PASSWORDS = "wifi_passwords";
    static final String DEFAULT_HOST = "xmaslights.local";
    static final int[] DEFAULT_PINS = {16, 17, 18, 19};
    static final int WALK_FULL = 0, WALK_HALF = 1, WALK_QUARTER = 2;
    static final int MAX_LIGHT = 100;     // "Light all" slider cap: full white on 1600 LEDs is ~50 A

    String host;
    int[] pins, counts;      // one entry per chain
    float spacingCm;
    int walkMode;
    boolean curtain;         // the chains are curtains (columns of the plan's length) rather than plain strands
    int red, green, blue;    // "Light all"
    String espFw, espBuild;  // firmware last seen on the controller (USB or network), "" = never
    String wifiSsid;         // the network the controller was last set up on
    String board;            // "devkit" or "domraem" as the controller last said, "" = never

    static Settings load(Context c, CodePlan plan) {
        SharedPreferences p = c.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        Settings s = new Settings();
        s.host = p.getString("host", DEFAULT_HOST);
        if (!s.parseChains(p.getString("chains", ""))) {
            int[] def = plan != null ? plan.chains : new int[]{400};
            s.pins = new int[def.length];
            s.counts = def.clone();
            for (int i = 0; i < def.length; i++) s.pins[i] = i < DEFAULT_PINS.length ? DEFAULT_PINS[i] : 16 + i;
        }
        s.spacingCm = p.getFloat("spacing_cm", 10f);
        s.walkMode = Math.max(WALK_FULL, Math.min(WALK_QUARTER, p.getInt("walk_mode", WALK_FULL)));
        s.curtain = p.getBoolean("curtain", true);
        s.red = p.getInt("red", 24);
        s.green = p.getInt("green", 24);
        s.blue = p.getInt("blue", 24);
        s.espFw = p.getString("esp_fw", "");
        s.espBuild = p.getString("esp_build", "");
        s.wifiSsid = p.getString("wifi_ssid", "");
        s.board = p.getString("board", "");
        return s;
    }

    void save(Context c) {
        c.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit()
                .putString("host", host)
                .putString("chains", chainsText())
                .putFloat("spacing_cm", spacingCm)
                .putInt("walk_mode", walkMode)
                .putBoolean("curtain", curtain)
                .putInt("red", red).putInt("green", green).putInt("blue", blue)
                .putString("esp_fw", espFw)
                .putString("esp_build", espBuild)
                .putString("wifi_ssid", wifiSsid)
                .putString("board", board)
                .apply();
    }

    static String password(Context c, String ssid) {
        return c.getSharedPreferences(PASSWORDS, Context.MODE_PRIVATE).getString(ssid, "");
    }

    static void savePassword(Context c, String ssid, String password) {
        c.getSharedPreferences(PASSWORDS, Context.MODE_PRIVATE).edit().putString(ssid, password).apply();
    }

    /** "16:400,17:400" – also the argument of the firmware's "cfg" command. */
    String chainsText() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < pins.length; i++) {
            if (i > 0) sb.append(',');
            sb.append(pins[i]).append(':').append(counts[i]);
        }
        return sb.toString();
    }

    private boolean parseChains(String text) {
        if (text == null || text.isEmpty()) return false;
        String[] parts = text.split(",");
        int[] p = new int[parts.length], n = new int[parts.length];
        try {
            for (int i = 0; i < parts.length; i++) {
                String[] pc = parts[i].split(":");
                p[i] = Integer.parseInt(pc[0].trim());
                n[i] = Integer.parseInt(pc[1].trim());
            }
        } catch (RuntimeException e) {
            return false;
        }
        pins = p;
        counts = n;
        return true;
    }

    int total() {
        int sum = 0;
        for (int c : counts) sum += Math.max(0, c);
        return sum;
    }

    String rgbCommand() {
        return String.format(Locale.US, "#%02X%02X%02X", red, green, blue);
    }
}
