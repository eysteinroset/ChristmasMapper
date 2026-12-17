package no.mappedchristmas.mapper;

import android.os.SystemClock;
import android.util.Log;

import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;

/**
 * Text commands to the ESP32 (MappedNet, UDP 4210; text in, one text reply). One background thread
 * works through a queue in order. Replies get lost on the weak WiFi, so each command gets up to 4
 * tries of 700 ms; every command is idempotent, so a repeat is safe. A newer "M" (lit set) replaces
 * the older ones still waiting: only the newest lit set matters.
 */
public final class Udp {
    private static final String TAG = "Udp";
    public static final int PORT = 4210;
    public static final int TRIES = 4;
    private static final int TIMEOUT_MS = 700;

    public interface Listener {
        /** On the UDP thread; tNs = SystemClock.elapsedRealtimeNanos() when the reply arrived. */
        void done(long tNs, String cmd, String reply);

        /** On the UDP thread: no reply after all tries. failuresInARow counts across commands. */
        void failed(String cmd, int failuresInARow);
    }

    private final String host;
    private final Listener listener;
    private final ArrayDeque<String> queue = new ArrayDeque<>();
    private final Thread thread;
    private boolean draining, closed;      // guarded by queue
    private int failuresInARow;            // UDP thread only

    public Udp(String host, Listener listener) {
        this.host = host;
        this.listener = listener;
        thread = new Thread(this::loop, "udp");
        thread.start();
    }

    /** Queues a command. A new "M" replaces older "M"s that have not been sent yet. */
    public void send(String cmd) {
        synchronized (queue) {
            if (draining || closed) return;
            if (cmd.startsWith("M")) queue.removeIf(c -> c.startsWith("M"));
            queue.addLast(cmd);
            queue.notifyAll();
        }
    }

    /** Drops everything that has not been sent yet. */
    public void clear() {
        synchronized (queue) {
            queue.clear();
        }
    }

    /** Sends what is queued (e.g. a final "0"), then stops; later send()s are ignored. */
    public void shutdown() {
        synchronized (queue) {
            draining = true;
            queue.notifyAll();
        }
    }

    /** Stops now; what is still queued is dropped. */
    public void close() {
        synchronized (queue) {
            closed = true;
            queue.clear();
            queue.notifyAll();
        }
    }

    private void loop() {
        byte[] buf = new byte[2048];
        while (true) {
            String cmd;
            synchronized (queue) {
                while (queue.isEmpty() && !draining && !closed) {
                    try {
                        queue.wait();
                    } catch (InterruptedException e) {
                        return;
                    }
                }
                if (closed || queue.isEmpty()) return;   // closed, or drained
                cmd = queue.pollFirst();
            }
            String reply = exchange(host, cmd, TRIES, buf);
            long t = SystemClock.elapsedRealtimeNanos();
            synchronized (queue) {
                if (closed) return;
            }
            if (reply != null) {
                failuresInARow = 0;
                listener.done(t, cmd, reply);
            } else {
                failuresInARow++;
                listener.failed(cmd, failuresInARow);
            }
        }
    }

    /** Sends and waits for the reply (call off the UI thread). Null if there was no answer. */
    public static String sendSync(String host, String cmd, int tries) {
        return exchange(host, cmd, tries, new byte[2048]);
    }

    /**
     * One socket per command, so a late reply to an earlier command can never be taken for this
     * one's; within a command any reply counts (a repeat is harmless).
     */
    private static String exchange(String host, String cmd, int tries, byte[] buf) {
        InetAddress addr;
        try {
            addr = InetAddress.getByName(host);
        } catch (IOException e) {
            Log.w(TAG, "bad host " + host + ": " + e);
            return null;
        }
        byte[] data = cmd.getBytes(StandardCharsets.UTF_8);
        try (DatagramSocket sock = new DatagramSocket()) {
            sock.setSoTimeout(TIMEOUT_MS);
            DatagramPacket out = new DatagramPacket(data, data.length, addr, PORT);
            DatagramPacket in = new DatagramPacket(buf, buf.length);
            for (int i = 0; i < tries; i++) {
                try {
                    sock.send(out);
                    in.setLength(buf.length);
                    sock.receive(in);
                    return new String(in.getData(), 0, in.getLength(), StandardCharsets.UTF_8).trim();
                } catch (SocketTimeoutException e) {
                    Log.w(TAG, shorten(cmd) + ": no reply, try " + (i + 1));
                } catch (IOException e) {
                    // No route yet (WiFi waking up): wait as long as a timeout would have.
                    Log.w(TAG, shorten(cmd) + ": " + e.getMessage() + ", try " + (i + 1));
                    try {
                        Thread.sleep(TIMEOUT_MS);
                    } catch (InterruptedException ie) {
                        return null;
                    }
                }
            }
        } catch (IOException e) {
            Log.w(TAG, "socket: " + e);
        }
        return null;
    }

    static String shorten(String cmd) {
        return cmd.length() > 24 ? cmd.substring(0, 24) + "…(" + cmd.length() + ")" : cmd;
    }
}
