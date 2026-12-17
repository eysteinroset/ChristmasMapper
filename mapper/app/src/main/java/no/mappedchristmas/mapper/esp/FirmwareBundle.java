package no.mappedchristmas.mapper.esp;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The firmware the app carries (assets/firmware, made by tools/fw.sh bundle): manifest.json and
 * the .bin files it names.
 *
 * <pre>
 * {"name":"livemap","chip":"esp32","build":"20261020-131500","flash_size":"4MB",
 *  "parts":[{"offset":4096,"file":"bootloader.bin"},{"offset":32768,"file":"partitions.bin"},
 *           {"offset":57344,"file":"boot_app0.bin"},{"offset":65536,"file":"app.bin"}],
 *  "erase":[{"offset":36864,"size":20480}]}
 * </pre>
 *
 * "erase" regions are written as 0xFF (the NVS partition: an old configuration must never
 * survive a new install). Everything is checked here, before anything touches the board.
 */
public final class FirmwareBundle {
    public static final String DIR = "firmware";
    private static final int SECTOR = 4096;

    /** Reads one file of the bundle by its name in the manifest. */
    public interface Loader {
        byte[] load(String file) throws IOException;
    }

    /** One region to write: a file, or an erase region (all 0xFF). */
    public static final class Region {
        public final int offset;
        public final String file;     // null for an erase region
        public final byte[] data;     // padded with 0xFF to a multiple of 4 bytes (as esptool does)
        public final String md5;      // of data

        Region(int offset, String file, byte[] data) {
            this.offset = offset;
            this.file = file;
            this.data = data;
            this.md5 = md5(data);
        }

        public boolean isErase() {
            return file == null;
        }

        /** End of the last 4 KiB sector the ROM erases for this region. */
        int sectorEnd() {
            return offset + (data.length + SECTOR - 1) / SECTOR * SECTOR;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "0x%05X %s (%d bytes)", offset, file != null ? file : "erase", data.length);
        }
    }

    public final String name, chip, build;
    public final int flashSize;
    /** Everything to write, sorted by offset. */
    public final List<Region> regions;

    private FirmwareBundle(String name, String chip, String build, int flashSize, List<Region> regions) {
        this.name = name;
        this.chip = chip;
        this.build = build;
        this.flashSize = flashSize;
        this.regions = Collections.unmodifiableList(regions);
    }

    public long totalBytes() {
        long t = 0;
        for (Region r : regions) t += r.data.length;
        return t;
    }

    /** "livemap 20261020-131500". */
    public String label() {
        return name + " " + build;
    }

    /** Parses and checks a manifest; throws with a reason if anything is off. */
    public static FirmwareBundle parse(String manifest, Loader loader) throws IOException {
        try {
            JSONObject j = new JSONObject(manifest);
            String name = j.getString("name");
            String chip = j.optString("chip", "esp32");
            String build = j.getString("build");
            if (!chip.equalsIgnoreCase("esp32"))
                throw new IOException("the bundle is for " + chip + ", not a classic ESP32");
            int flashSize = parseSize(j.optString("flash_size", "4MB"));
            List<Region> regions = new ArrayList<>();
            JSONArray parts = j.getJSONArray("parts");
            if (parts.length() == 0) throw new IOException("no parts");
            for (int i = 0; i < parts.length(); i++) {
                JSONObject p = parts.getJSONObject(i);
                int offset = p.getInt("offset");
                String file = p.getString("file");
                if (file.isEmpty() || file.contains("..") || file.startsWith("/"))
                    throw new IOException("bad file name " + file);
                byte[] data = loader.load(file);
                if (data == null || data.length == 0) throw new IOException(file + " is empty");
                regions.add(new Region(offset, file, padTo4(data)));
            }
            JSONArray erase = j.optJSONArray("erase");
            if (erase != null) {
                for (int i = 0; i < erase.length(); i++) {
                    JSONObject e = erase.getJSONObject(i);
                    int offset = e.getInt("offset"), size = e.getInt("size");
                    if (size <= 0 || size % SECTOR != 0)
                        throw new IOException(String.format(Locale.ROOT, "erase size %d is not whole sectors", size));
                    byte[] ff = new byte[size];
                    Arrays.fill(ff, (byte) 0xFF);
                    regions.add(new Region(offset, null, ff));
                }
            }
            regions.sort((a, b) -> Integer.compare(a.offset, b.offset));
            check(regions, flashSize);
            return new FirmwareBundle(name, chip, build, flashSize, regions);
        } catch (JSONException e) {
            throw new IOException("manifest: " + e.getMessage(), e);
        }
    }

    private static void check(List<Region> regions, int flashSize) throws IOException {
        Region prev = null;
        for (Region r : regions) {
            if (r.offset < 0 || r.offset % SECTOR != 0)
                throw new IOException(String.format(Locale.ROOT, "%s: offset not on a 4 KiB sector", r));
            if ((long) r.sectorEnd() > flashSize)
                throw new IOException(r + " does not fit in the flash");
            // The ROM erases whole sectors, so regions must not share one.
            if (prev != null && r.offset < prev.sectorEnd())
                throw new IOException(prev + " overlaps " + r);
            if (!r.isErase()) {
                if (r.offset == 0x1000 && (r.data[0] & 0xFF) != 0xE9)
                    throw new IOException(r.file + " is not a bootloader image (no 0xE9 header)");
                if (r.offset == 0x8000 && ((r.data[0] & 0xFF) != 0xAA || (r.data[1] & 0xFF) != 0x50))
                    throw new IOException(r.file + " is not a partition table");
                if (r.offset == 0x10000 && (r.data[0] & 0xFF) != 0xE9)
                    throw new IOException(r.file + " is not an app image (no 0xE9 header)");
            }
            prev = r;
        }
    }

    static int parseSize(String s) throws IOException {
        String t = s.trim().toUpperCase(Locale.ROOT);
        if (t.endsWith("MB")) {
            try {
                int mb = Integer.parseInt(t.substring(0, t.length() - 2).trim());
                if (mb == 1 || mb == 2 || mb == 4 || mb == 8 || mb == 16) return mb << 20;
            } catch (NumberFormatException ignored) {
            }
        }
        throw new IOException("unknown flash size " + s);
    }

    static byte[] padTo4(byte[] data) {
        if (data.length % 4 == 0) return data;
        byte[] p = Arrays.copyOf(data, (data.length + 3) / 4 * 4);
        Arrays.fill(p, data.length, p.length, (byte) 0xFF);
        return p;
    }

    public static String md5(byte[] data) {
        try {
            MessageDigest md = MessageDigest.getInstance("MD5");
            byte[] d = md.digest(data);
            StringBuilder sb = new StringBuilder(32);
            for (byte b : d) sb.append(String.format(Locale.ROOT, "%02x", b & 0xFF));
            return sb.toString();
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException(e);
        }
    }

    // ---- loading from the app (Android)

    /**
     * The bundle in the app's assets, or null when there is none (no manifest). Throws when there
     * is one but it is broken.
     */
    public static FirmwareBundle fromAssets(android.content.res.AssetManager assets) throws IOException {
        String manifest;
        try (InputStream in = assets.open(DIR + "/manifest.json")) {
            manifest = new String(readAll(in), StandardCharsets.UTF_8);
        } catch (FileNotFoundException e) {
            return null;
        }
        try {
            return parse(manifest, file -> {
                try (InputStream in = assets.open(DIR + "/" + file)) {
                    return readAll(in);
                }
            });
        } catch (FileNotFoundException e) {
            // Only the manifest is checked in; the .bin files come from "tools/fw.sh bundle livemap".
            return null;
        }
    }

    static byte[] readAll(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        byte[] buf = new byte[65536];
        for (int n; (n = in.read(buf)) > 0; ) b.write(buf, 0, n);
        return b.toByteArray();
    }
}
