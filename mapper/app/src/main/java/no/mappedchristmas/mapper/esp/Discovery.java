package no.mappedchristmas.mapper.esp;

import android.content.Context;
import android.net.wifi.WifiManager;
import android.util.Log;

import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Finds controllers on the WiFi. Livemap firmware broadcasts a beacon to UDP 4211 every 2 s:
 * "MC <host> <ip> <rssi> <fw> <build>". Older MappedNet firmware has no beacon, so a "v" is also
 * broadcast to the command port 4210 once a second from the same socket; MappedNet answers the
 * sender, which finds those too. Blocking: call off the UI thread.
 */
public final class Discovery {
    private static final String TAG = "Discovery";
    public static final int BEACON_PORT = 4211;
    public static final int COMMAND_PORT = 4210;

    public static final class Found {
        public final String ip;
        public String host, fw, build;
        public int rssi;            // 0 = unknown

        Found(String ip) {
            this.ip = ip;
        }
    }

    private Discovery() {}

    /**
     * Listens for up to maxMs; stops early once something was found and minMs have passed
     * (a beacon comes every 2 s, so minMs ~2.5 s catches every controller).
     */
    public static List<Found> run(Context c, int minMs, int maxMs) {
        Map<String, Found> found = new LinkedHashMap<>();
        WifiManager wifi = (WifiManager) c.getApplicationContext().getSystemService(Context.WIFI_SERVICE);
        WifiManager.MulticastLock lock = null;
        try {
            // Some phones drop broadcast packets while the screen is on unless this is held.
            if (wifi != null) {
                lock = wifi.createMulticastLock("mapper-discovery");
                lock.setReferenceCounted(false);
                lock.acquire();
            }
        } catch (RuntimeException e) {
            Log.w(TAG, "multicast lock: " + e);
            lock = null;
        }
        try (DatagramSocket s = new DatagramSocket(null)) {
            s.setReuseAddress(true);
            s.setBroadcast(true);
            s.bind(new InetSocketAddress(BEACON_PORT));
            s.setSoTimeout(200);
            byte[] buf = new byte[512];
            DatagramPacket in = new DatagramPacket(buf, buf.length);
            byte[] v = "v".getBytes(StandardCharsets.US_ASCII);
            InetAddress all = InetAddress.getByName("255.255.255.255");
            long t0 = System.nanoTime(), lastProbe = 0;
            while (true) {
                long ms = (System.nanoTime() - t0) / 1_000_000L;
                if (ms >= maxMs || (ms >= minMs && !found.isEmpty())) break;
                if (lastProbe == 0 || ms - lastProbe >= 1000) {
                    lastProbe = Math.max(1, ms);
                    try {
                        s.send(new DatagramPacket(v, v.length, all, COMMAND_PORT));
                    } catch (IOException e) {
                        Log.w(TAG, "probe: " + e.getMessage());
                    }
                }
                try {
                    in.setLength(buf.length);
                    s.receive(in);
                } catch (SocketTimeoutException e) {
                    continue;
                }
                String text = new String(in.getData(), 0, in.getLength(), StandardCharsets.UTF_8).trim();
                String from = in.getAddress() != null ? in.getAddress().getHostAddress() : null;
                Found f = parse(text, from);
                if (f == null) continue;
                Found old = found.get(f.ip);
                if (old == null) found.put(f.ip, f);
                else merge(old, f);
            }
        } catch (IOException e) {
            Log.w(TAG, "discovery: " + e);
        } finally {
            if (lock != null && lock.isHeld()) lock.release();
        }
        return new ArrayList<>(found.values());
    }

    /** A beacon or a "v" reply → what it says; null if it is neither. */
    public static Found parse(String text, String fromIp) {
        if (text.startsWith("MC ")) {
            String[] t = text.split("\\s+");
            if (t.length < 3) return null;
            Found f = new Found(t[2]);
            f.host = t[1];
            if (t.length > 3) {
                try {
                    f.rssi = Integer.parseInt(t[3]);
                } catch (NumberFormatException ignored) {
                }
            }
            if (t.length > 4) f.fw = t[4];
            if (t.length > 5) f.build = t[5];
            return f;
        }
        if (fromIp == null) return null;
        BoardInfo b = BoardInfo.fromVersion(text);
        if (b == null) return null;
        Found f = new Found(fromIp);
        f.fw = b.fw;
        f.build = b.build;
        return f;
    }

    private static void merge(Found into, Found f) {
        if (f.host != null) into.host = f.host;
        if (f.fw != null) into.fw = f.fw;
        if (f.build != null) into.build = f.build;
        if (f.rssi != 0) into.rssi = f.rssi;
    }
}
