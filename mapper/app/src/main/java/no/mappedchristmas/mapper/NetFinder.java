package no.mappedchristmas.mapper;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;

import no.mappedchristmas.mapper.esp.Discovery;

import java.util.List;
import java.util.Locale;

/**
 * "Find controller on the network": listens for the controllers' beacons (Discovery) on a background
 * thread; one found = taken, several = the user picks. Used by the setup screen and the guide.
 */
final class NetFinder {
    interface Callback {
        /** On the UI thread: f = the controller to use (its IP), or null if none was found. */
        void done(Discovery.Found f, String text);
    }

    private NetFinder() {}

    static void run(Activity a, Callback cb) {
        new Thread(() -> {
            List<Discovery.Found> found = Discovery.run(a, 2500, 4000);
            a.runOnUiThread(() -> {
                if (a.isFinishing() || a.isDestroyed()) return;
                if (found.isEmpty()) {
                    cb.done(null, a.getString(R.string.find_none));
                } else if (found.size() == 1) {
                    cb.done(found.get(0), describe(a, found.get(0)));
                } else {
                    String[] items = new String[found.size()];
                    for (int i = 0; i < items.length; i++) items[i] = describe(a, found.get(i));
                    new AlertDialog.Builder(a)
                            .setTitle(R.string.find_pick_title)
                            .setItems(items, (d, w) -> cb.done(found.get(w), items[w]))
                            .setNegativeButton(R.string.cancel, null)
                            .show();
                }
            });
        }, "discovery").start();
    }

    /** "Found xmaslights at 10.0.0.52 · −67 dBm · livemap 20261020-131500". */
    static String describe(Context c, Discovery.Found f) {
        String who = f.host != null ? f.host : f.fw != null ? f.fw : "?";
        String s = f.rssi != 0
                ? c.getString(R.string.find_found_rssi, who, f.ip, dbm(f.rssi))
                : c.getString(R.string.find_found, who, f.ip);
        if (f.fw != null && f.host != null) s += " · " + f.fw + (f.build != null ? " " + f.build : "");
        else if (f.build != null) s += " · " + f.build;
        return s;
    }

    /** −67 with a real minus sign, as on the rest of the screens. */
    static String dbm(int rssi) {
        return String.format(Locale.ROOT, "%d", rssi).replace('-', '−');
    }
}
