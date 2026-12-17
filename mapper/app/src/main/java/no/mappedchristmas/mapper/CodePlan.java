package no.mappedchristmas.mapper;

import android.content.Context;
import android.util.Base64;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;

/**
 * The code plan from tools/gen_codes.py (assets/codeplan.json): the 12-slot colour word of every
 * LED, the chains it was made for and the column length. The firmware has the same table built in.
 */
final class CodePlan {
    static final double CODE_HZ = 10;     // slots per second ("K10")
    static final int MAX_LIT = 600;       // planner: LEDs lit at once

    final int nLeds, columnLen;
    final int[] chains;
    private final JSONArray codes, codeIndex;

    static CodePlan load(Context c) throws IOException, JSONException {
        try (InputStream in = c.getAssets().open("codeplan.json")) {
            ByteArrayOutputStream b = new ByteArrayOutputStream();
            byte[] buf = new byte[16384];
            for (int n; (n = in.read(buf)) > 0; ) b.write(buf, 0, n);
            return new CodePlan(new JSONObject(b.toString(StandardCharsets.UTF_8.name())));
        }
    }

    private CodePlan(JSONObject j) throws JSONException {
        nLeds = j.getInt("n_leds");
        columnLen = j.optInt("column_len", 20);
        JSONArray ch = j.optJSONArray("chains");
        if (ch != null && ch.length() > 0) {
            chains = new int[ch.length()];
            for (int i = 0; i < chains.length; i++) chains[i] = ch.getInt(i);
        } else {
            chains = new int[]{nLeds};
        }
        codes = j.getJSONArray("codes");
        codeIndex = j.optJSONArray("code_index");
        if (codes.length() < nLeds) throw new JSONException("codes: " + codes.length() + " < " + nLeds);
    }

    /** LEDs that can be mapped with these chain lengths: all of them, but no more than the plan has codes for. */
    int usable(int[] counts) {
        long sum = 0;
        for (int c : counts) sum += Math.max(0, c);
        return (int) Math.min(sum, nLeds);
    }

    /** Chain lengths cut where the plan's codes run out; empty chains dropped. */
    int[] usableChains(int[] counts) {
        int left = nLeds, k = 0;
        int[] out = new int[counts.length];
        for (int c : counts) {
            int take = Math.min(Math.max(0, c), left);
            if (take > 0) out[k++] = take;
            left -= take;
        }
        int[] r = new int[k];
        System.arraycopy(out, 0, r, 0, k);
        return r;
    }

    /** The engine configuration (LiveNative.create) for what the user set up. */
    String engineConfig(int[] counts, double spacingM, int walkMode, boolean curtain, double focalPx, int width, int height)
            throws JSONException {
        int n = usable(counts);
        JSONObject o = new JSONObject();
        o.put("n_leds", n);
        JSONArray ch = new JSONArray();
        for (int c : usableChains(counts)) ch.put(c);
        o.put("chains", ch);
        o.put("column_len", curtain ? columnLen : 0);   // 0 = a plain strand: neighbours are id +- 1 only
        o.put("led_spacing_m", spacingM);
        JSONArray cs = new JSONArray(), ci = new JSONArray();
        for (int i = 0; i < n; i++) {
            cs.put(codes.getString(i));
            ci.put(codeIndex != null && i < codeIndex.length() ? codeIndex.getInt(i) : i);
        }
        o.put("codes", cs);
        o.put("code_index", ci);
        o.put("code_hz", CODE_HZ);
        o.put("max_lit", MAX_LIT);
        o.put("width", width);
        o.put("height", height);
        o.put("focal_px", focalPx);
        o.put("walk_mode", walkMode);
        return o.toString();
    }

    /** The "M" command that lights LEDs 1..n (bit id - 1, standard base64, as live::encode_lit). */
    static String litAll(int n) {
        byte[] b = new byte[(n + 7) / 8];
        for (int i = 0; i < n; i++) b[i / 8] |= (byte) (1 << (i % 8));
        return "M" + Base64.encodeToString(b, Base64.NO_WRAP);
    }
}
