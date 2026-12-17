package no.mappedchristmas.mapper;

import android.content.Context;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

/**
 * A 3D LED map (map3d.json): z up, trunk at x = y = 0. The live mapper adds "status" (mapped /
 * approx / interp per LED), "sigma" and "scale_m"; older batch maps have none of them.
 */
public final class LedMap {
    static final String FILE = "map3d.json";

    public int[] ids = new int[0];
    public float[] xyz = new float[0];     // 3 per LED, same order as ids
    public int[] views = new int[0];
    public byte[] status = new byte[0];    // LiveNative.LED_*, same order as ids (MAPPED if the file has none)
    public float[] sigma = new float[0];   // 0 = unknown
    public int[] missing = new int[0], refs = new int[0];
    public List<String> files = new ArrayList<>();
    public int total;
    public double medianErrorPx;
    public boolean metric;                 // coordinates in metres
    public int mapped, approx, interp;
    public boolean hasStatus;

    /** Where the app keeps its map (next to the recordings). */
    static File file(Context c) {
        File dir = c.getExternalFilesDir(null);
        return new File(dir != null ? dir : c.getFilesDir(), FILE);
    }

    public static LedMap parse(String json) throws JSONException {
        JSONObject j = new JSONObject(json);
        LedMap m = new LedMap();
        JSONObject leds = j.getJSONObject("leds"), views = j.optJSONObject("views");
        int n = leds.length();
        m.ids = new int[n];
        m.xyz = new float[3 * n];
        m.views = new int[n];
        m.status = new byte[n];
        m.sigma = new float[n];
        Object st = j.opt("status"), sg = j.opt("sigma");
        m.hasStatus = st instanceof JSONObject || st instanceof JSONArray;
        int k = 0;
        for (Iterator<String> it = leds.keys(); it.hasNext(); k++) {
            String key = it.next();
            JSONArray p = leds.getJSONArray(key);
            int id = Integer.parseInt(key);
            m.ids[k] = id;
            for (int c = 0; c < 3; c++) m.xyz[3 * k + c] = (float) p.getDouble(c);
            m.views[k] = views != null ? views.optInt(key) : 0;
            m.status[k] = (byte) (m.hasStatus ? statusOf(perLed(st, key, id)) : LiveNative.LED_MAPPED);
            Object s = perLed(sg, key, id);
            m.sigma[k] = s instanceof Number ? ((Number) s).floatValue() : 0f;
            if (m.status[k] == LiveNative.LED_APPROX || m.status[k] == LiveNative.LED_GLIMPSE) m.approx++;
            else if (m.status[k] == LiveNative.LED_INTERP) m.interp++;
            else m.mapped++;
        }
        m.missing = ints(j.optJSONArray("missing"));
        m.refs = ints(j.optJSONArray("refs"));
        m.total = j.optInt("total", n + m.missing.length);
        m.medianErrorPx = j.optDouble("median_error_px", 0);
        m.metric = j.optDouble("scale_m", 0) > 0 || j.optString("units", "").toLowerCase(Locale.ROOT).contains("metre");
        JSONArray f = j.optJSONArray("files");
        if (f != null) for (int i = 0; i < f.length(); i++) m.files.add(f.getString(i));
        return m;
    }

    /** A per-LED value from {"<id>": v} or [v for id 1..n]; null if absent. */
    private static Object perLed(Object container, String key, int id) {
        if (container instanceof JSONObject) return ((JSONObject) container).opt(key);
        if (container instanceof JSONArray) return ((JSONArray) container).opt(id - 1);
        return null;
    }

    /** A status as a number (LiveNative.LED_*) or a name ("mapped", "approx", "interp", "seen"). */
    private static int statusOf(Object v) {
        if (v instanceof Number) return ((Number) v).intValue();
        if (v instanceof String) {
            String s = ((String) v).toLowerCase(Locale.ROOT);
            if (s.startsWith("glimpse")) return LiveNative.LED_GLIMPSE;
            if (s.startsWith("approx")) return LiveNative.LED_APPROX;
            if (s.startsWith("interp")) return LiveNative.LED_INTERP;
            if (s.startsWith("seen")) return LiveNative.LED_SEEN;
            if (s.startsWith("unknown")) return LiveNative.LED_UNKNOWN;
        }
        return LiveNative.LED_MAPPED;
    }

    public static LedMap load(File file) throws IOException, JSONException {
        try (FileInputStream in = new FileInputStream(file)) {
            byte[] b = new byte[(int) file.length()];
            int off = 0;
            while (off < b.length) {
                int r = in.read(b, off, b.length - off);
                if (r < 0) break;
                off += r;
            }
            return parse(new String(b, 0, off, StandardCharsets.UTF_8));
        }
    }

    private static int[] ints(JSONArray a) throws JSONException {
        if (a == null) return new int[0];
        int[] r = new int[a.length()];
        for (int i = 0; i < r.length; i++) r[i] = a.getInt(i);
        return r;
    }

    /** "51,88,107" */
    public static String join(int[] ids) {
        StringBuilder sb = new StringBuilder();
        for (int i : ids) {
            if (sb.length() > 0) sb.append(',');
            sb.append(i);
        }
        return sb.toString();
    }
}
