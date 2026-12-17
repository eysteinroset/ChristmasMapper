package no.mappedchristmas.mapper.esp;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * What the controller told us about itself: the "v" line, the "st" status JSON and the "cfg"
 * chain JSON. The parsers are lenient (a JSON line with a missing closing brace still counts),
 * because a half-broken answer is far more useful on the setup screen than none.
 */
public final class BoardInfo {
    /** "livemap 20261020-131500 built Oct 20 2026 13:15:00, 1600 LEDs on 4 chains" (older sketches have no build id). */
    static final Pattern VERSION = Pattern.compile(
            "^([A-Za-z][\\w-]*)\\s+(?:(?!built\\b)(\\S+)\\s+)?built\\s+([^,]+?)\\s*(?:,\\s*(\\d+) LEDs on (\\d+) chains?)?\\s*$");
    public static final Pattern VERSION_REPLY = Pattern.compile("^[A-Za-z][\\w-]*\\s+(?:\\S+\\s+)?built\\s");
    public static final Pattern STATUS_REPLY = Pattern.compile("\\{\\s*\"fw\"\\s*:");
    /** "cfg" and the boot banner: {"board":"domraem","chains":[…  (older firmware starts with "chains"). */
    public static final Pattern CONFIG_REPLY = Pattern.compile(
            "\\{\\s*(?:\"board\"\\s*:\\s*\"[^\"]*\"\\s*,\\s*)?\"chains\"\\s*:");
    public static final Pattern SCAN_REPLY = Pattern.compile("\\{\\s*\"networks\"\\s*:");

    public String fw;            // "livemap", "blinktest", …; null = no firmware answered
    public String build;         // "20261020-131500"; null if the firmware does not say
    public String builtAt;       // "Oct 20 2026 13:15:00"
    public String version;       // the raw "v" line
    public String ssid, ip, host, reset;
    public int rssi;             // dBm, 0 = unknown / not connected
    public String net;           // "eth" or "wifi": which network ip is on (null = old firmware: WiFi)
    public String board;         // "devkit" or "domraem" (livemap); null = the firmware does not say
    public int[] pins = new int[0], counts = new int[0];
    public int total = -1, max = -1;
    /** Whether the phone reached the board over UDP at {@link #ip} (null = not tested). A board on another
     *  WiFi than the phone reports an address the phone cannot use. */
    public Boolean reachable;
    /** The pins the firmware can drive ("pins" in st/cfg); empty if it does not say. */
    public int[] usablePins = new int[0];
    public int maxChains = -1;
    public boolean statusKnown, chainsKnown;

    public boolean answered() {
        return fw != null;
    }

    /** On a network (WiFi or Ethernet) with an address. */
    public boolean wifiConnected() {
        return ip != null && !ip.isEmpty();
    }

    public boolean ethernet() {
        return wifiConnected() && "eth".equals(net);
    }

    public boolean domraem() {
        return "domraem".equals(board);
    }

    /** Parses a "v" reply; null if the line is not one. */
    public static BoardInfo fromVersion(String line) {
        Matcher m = VERSION.matcher(line.trim());
        if (!m.find()) return null;
        BoardInfo b = new BoardInfo();
        b.version = line.trim();
        b.fw = m.group(1);
        b.build = m.group(2);
        b.builtAt = m.group(3);
        if (m.group(4) != null) b.total = Integer.parseInt(m.group(4));
        return b;
    }

    /** Takes the fields of an "st" reply. */
    public void applyStatus(String line) {
        JSONObject j = lenientJson(line);
        if (j != null) {
            if (j.has("fw")) fw = j.optString("fw", fw);
            if (j.has("build")) build = emptyToNull(j.optString("build"));
            ssid = j.optString("ssid", ssid);
            ip = j.optString("ip", ip);
            host = j.optString("host", host);
            reset = j.optString("reset", reset);
            rssi = j.optInt("rssi", rssi);
            if (j.has("net")) net = emptyToNull(j.optString("net"));
            applyChains(j);
            statusKnown = true;
            return;
        }
        // Not even close to JSON: pick out what we can.
        String v;
        if ((v = str(line, "fw")) != null) fw = v;
        if ((v = str(line, "build")) != null) build = emptyToNull(v);
        if ((v = str(line, "ssid")) != null) ssid = v;
        if ((v = str(line, "ip")) != null) ip = v;
        if ((v = str(line, "host")) != null) host = v;
        if ((v = str(line, "net")) != null) net = emptyToNull(v);
        Integer r = num(line, "rssi");
        if (r != null) rssi = r;
        chainsFromText(line);
        statusKnown = fw != null;
    }

    /** Takes the chains of a "cfg" reply (or of the JSON line printed at boot). */
    public void applyConfig(String line) {
        JSONObject j = lenientJson(line);
        if (j != null) applyChains(j);
        else chainsFromText(line);
    }

    private void applyChains(JSONObject j) {
        if (j.has("board")) board = emptyToNull(j.optString("board"));
        JSONArray ch = j.optJSONArray("chains");
        if (ch != null) {
            int[] p = new int[ch.length()], n = new int[ch.length()];
            for (int i = 0; i < ch.length(); i++) {
                JSONObject c = ch.optJSONObject(i);
                if (c == null) continue;
                p[i] = c.optInt("pin", -1);
                n[i] = c.optInt("n", 0);
            }
            pins = p;
            counts = n;
            chainsKnown = true;
        }
        if (j.has("total")) total = j.optInt("total", total);
        if (j.has("max")) max = j.optInt("max", max);
        if (j.has("max_chains")) maxChains = j.optInt("max_chains", maxChains);
        JSONArray up = j.optJSONArray("pins");
        if (up != null && up.length() > 0) {
            int[] u = new int[up.length()];
            for (int i = 0; i < up.length(); i++) u[i] = up.optInt(i, -1);
            usablePins = u;
        }
    }

    private static final Pattern CHAIN = Pattern.compile("\\{\\s*\"pin\"\\s*:\\s*(\\d+)\\s*,\\s*\"n\"\\s*:\\s*(\\d+)\\s*\\}");

    private void chainsFromText(String line) {
        String b = str(line, "board");
        if (b != null) board = b;
        int k = line.indexOf("\"chains\"");
        if (k < 0) return;
        List<int[]> found = new ArrayList<>();
        Matcher m = CHAIN.matcher(line.substring(k));
        while (m.find()) found.add(new int[]{Integer.parseInt(m.group(1)), Integer.parseInt(m.group(2))});
        pins = new int[found.size()];
        counts = new int[found.size()];
        for (int i = 0; i < found.size(); i++) {
            pins[i] = found.get(i)[0];
            counts[i] = found.get(i)[1];
        }
        chainsKnown = true;
        Integer t = num(line, "total");
        if (t != null) total = t;
    }

    public int chainTotal() {
        int t = 0;
        for (int c : counts) t += Math.max(0, c);
        return t;
    }

    /** True if the board's chains are exactly these. */
    public boolean sameChains(int[] p, int[] n) {
        if (!chainsKnown || p.length != pins.length) return false;
        for (int i = 0; i < p.length; i++) if (p[i] != pins[i] || n[i] != counts[i]) return false;
        return true;
    }

    /** A network from "scan". */
    public static final class Network {
        public final String ssid;
        public final int rssi;

        Network(String ssid, int rssi) {
            this.ssid = ssid;
            this.rssi = rssi;
        }
    }

    /** The networks of a "scan" reply: one entry per name (the strongest), hidden ones left out, strongest first. */
    public static List<Network> parseScan(String line) {
        JSONObject j = lenientJson(line);
        Map<String, Integer> best = new LinkedHashMap<>();
        if (j != null) {
            JSONArray a = j.optJSONArray("networks");
            if (a != null) {
                for (int i = 0; i < a.length(); i++) {
                    JSONObject n = a.optJSONObject(i);
                    if (n == null) continue;
                    String s = n.optString("ssid", "");
                    int r = n.optInt("rssi", -100);
                    if (s.isEmpty()) continue;
                    Integer old = best.get(s);
                    if (old == null || r > old) best.put(s, r);
                }
            }
        }
        List<Network> out = new ArrayList<>();
        for (Map.Entry<String, Integer> e : best.entrySet()) out.add(new Network(e.getKey(), e.getValue()));
        Collections.sort(out, (x, y) -> Integer.compare(y.rssi, x.rssi));
        return out;
    }

    // ---- lenient JSON

    /** The JSON object in line; tolerates text before it and a missing closing brace/quote. */
    static JSONObject lenientJson(String line) {
        int a = line.indexOf('{');
        if (a < 0) return null;
        String s = line.substring(a).trim();
        for (String tail : new String[]{"", "}", "\"}", "]}", "}]}"}) {
            try {
                return new JSONObject(s + tail);
            } catch (JSONException ignored) {
            }
        }
        return null;
    }

    private static String str(String line, String key) {
        Matcher m = Pattern.compile("\"" + Pattern.quote(key) + "\"\\s*:\\s*\"((?:[^\"\\\\]|\\\\.)*)\"").matcher(line);
        return m.find() ? m.group(1).replaceAll("\\\\(.)", "$1") : null;
    }

    private static Integer num(String line, String key) {
        Matcher m = Pattern.compile("\"" + Pattern.quote(key) + "\"\\s*:\\s*(-?\\d+)").matcher(line);
        return m.find() ? Integer.parseInt(m.group(1)) : null;
    }

    private static String emptyToNull(String s) {
        return s == null || s.isEmpty() ? null : s;
    }

    /** The "cfg" argument for chains: "16:400,17:400". */
    public static String chainsText(int[] pins, int[] counts) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < pins.length; i++) {
            if (i > 0) sb.append(',');
            sb.append(pins[i]).append(':').append(counts[i]);
        }
        return sb.toString();
    }
}
