package no.mappedchristmas.mapper;

import android.content.Context;

import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.net.URLDecoder;
import java.net.URLEncoder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Saved "Draw live" drawings: one JSON file per drawing in <files>/drawings/, named after the drawing
 * (URL-encoded). {"name": .., "leds": n, "rgb": "rrggbb" x n, "paint": "ttaabb" x n}, index = LED id - 1,
 * rgb 000000 = not painted; paint = the living paint (type, a, b as in firmware/livemap/paint.h), missing
 * in old files = plain colour.
 */
final class DrawStore {
    /** What was on the canvas when the screen was last left; not shown in the list. */
    static final String AUTO = ".autosave";

    private DrawStore() {}

    private static File dir(Context c) {
        File base = c.getExternalFilesDir(null);
        File d = new File(base != null ? base : c.getFilesDir(), "drawings");
        d.mkdirs();
        return d;
    }

    private static File file(Context c, String name) throws Exception {
        return new File(dir(c), URLEncoder.encode(name, "UTF-8") + ".json");
    }

    /** The saved names, sorted (without the autosave). */
    static List<String> list(Context c) {
        List<String> out = new ArrayList<>();
        File[] files = dir(c).listFiles();
        if (files != null) {
            for (File f : files) {
                String n = f.getName();
                if (!n.endsWith(".json")) continue;
                try {
                    n = URLDecoder.decode(n.substring(0, n.length() - 5), "UTF-8");
                } catch (Exception e) {
                    continue;
                }
                if (!n.equals(AUTO)) out.add(n);
            }
        }
        Collections.sort(out, String.CASE_INSENSITIVE_ORDER);
        return out;
    }

    private static final char[] HEX = "0123456789abcdef".toCharArray();

    private static String hex(int[] a) {
        char[] out = new char[6 * a.length];
        for (int i = 0; i < a.length; i++)
            for (int k = 0; k < 6; k++) out[6 * i + k] = HEX[(a[i] >> (20 - 4 * k)) & 15];
        return new String(out);
    }

    private static int[] unhex(String s) {
        int[] out = new int[s.length() / 6];
        for (int i = 0; i < out.length; i++) out[i] = Integer.parseInt(s.substring(6 * i, 6 * i + 6), 16);
        return out;
    }

    /** canvas = {rgb, meta}, both by LED id - 1. */
    static void save(Context c, String name, int[][] canvas) throws Exception {
        int[] byId = canvas[0];
        JSONObject j = new JSONObject();
        j.put("name", name);
        j.put("leds", byId.length);
        j.put("rgb", hex(byId));
        j.put("paint", hex(canvas[1]));
        File f = file(c, name), tmp = new File(f.getPath() + ".tmp");
        try (FileOutputStream o = new FileOutputStream(tmp)) {
            o.write(j.toString().getBytes(StandardCharsets.UTF_8));
        }
        if (!tmp.renameTo(f)) throw new java.io.IOException("rename " + f);
    }

    /** {rgb, meta} by LED id - 1, or null when there is no such drawing. */
    static int[][] load(Context c, String name) throws Exception {
        File f = file(c, name);
        if (!f.exists()) return null;
        JSONObject j = new JSONObject(new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
        int[] rgb = unhex(j.getString("rgb"));
        int[] meta = j.has("paint") ? unhex(j.getString("paint")) : new int[rgb.length];
        return new int[][]{rgb, meta};
    }

    static void delete(Context c, String name) {
        try {
            file(c, name).delete();
        } catch (Exception ignored) {
        }
    }
}
