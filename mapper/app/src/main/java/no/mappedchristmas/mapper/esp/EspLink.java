package no.mappedchristmas.mapper.esp;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The firmware's text protocol over the serial port: commands are lines ending in '\n', every
 * line the board prints is a line (CR LF). One thread at a time uses a link. Every line in both
 * directions is also handed to the {@link Listener} (the log on screen).
 */
public final class EspLink {
    public interface Listener {
        /** out = true for what we sent. Called on the thread that uses the link. */
        void line(String line, boolean out);
    }

    private static final int MAX_LINE = 4096;

    private final Port port;
    private final ByteArrayOutputStream partial = new ByteArrayOutputStream(256);
    private final ArrayDeque<String> lines = new ArrayDeque<>();
    private final byte[] buf = new byte[1024];
    private volatile Listener listener;
    private String lastLine;

    public EspLink(Port port) {
        this.port = port;
    }

    public Port port() {
        return port;
    }

    public void setListener(Listener l) {
        listener = l;
    }

    /** Sends one command line. */
    public void send(String cmd) throws IOException {
        port.write((cmd + "\n").getBytes(StandardCharsets.UTF_8));
        Listener l = listener;
        if (l != null) l.line(cmd, true);
    }

    /** The next line, waiting up to timeoutMs (0 = only what is there already); null if none. */
    public String readLine(long timeoutMs) throws IOException {
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (lines.isEmpty()) {
            long left = (deadline - System.nanoTime()) / 1_000_000L;
            int n = port.read(buf, 0, buf.length, (int) Math.max(0, Math.min(left, Integer.MAX_VALUE)));
            if (n > 0) feed(buf, n);
            else if (left <= 0) return null;
        }
        return lines.poll();
    }

    /** Reads lines until one matches (find) or the time is up; the others are only logged. */
    public Matcher waitFor(Pattern p, long timeoutMs) throws IOException {
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (true) {
            long left = (deadline - System.nanoTime()) / 1_000_000L;
            if (left < 0) return null;
            String line = readLine(left);
            if (line == null) return null;
            Matcher m = p.matcher(line);
            if (m.find()) {
                lastLine = line;
                return m;
            }
        }
    }

    /** The whole line of the last match of {@link #waitFor} / {@link #request}. */
    public String lastLine() {
        return lastLine;
    }

    /** Drops (but logs) what has arrived, then sends cmd and waits for a matching line. */
    public Matcher request(String cmd, Pattern reply, long timeoutMs) throws IOException {
        drain();
        send(cmd);
        return waitFor(reply, timeoutMs);
    }

    /** Takes every complete line that has arrived (they go to the log). */
    public void drain() throws IOException {
        while (readLine(0) != null) {
            // logged in feed()
        }
    }

    /** Forgets a half-received line and queued lines (after raw binary traffic). */
    public void reset() {
        partial.reset();
        lines.clear();
    }

    private void feed(byte[] b, int n) {
        for (int i = 0; i < n; i++) {
            int v = b[i] & 0xFF;
            if (v == '\n') {
                byte[] raw = partial.toByteArray();
                partial.reset();
                int len = raw.length;
                while (len > 0 && (raw[len - 1] == '\r' || raw[len - 1] == 0)) len--;
                String line = clean(new String(raw, 0, len, StandardCharsets.UTF_8));
                lines.add(line);
                Listener l = listener;
                if (l != null) l.line(line, false);
            } else if (partial.size() < MAX_LINE) {
                partial.write(v);
            }
        }
    }

    /** Control characters (boot noise) become '.', so the log stays readable. */
    private static String clean(String s) {
        StringBuilder sb = null;
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c < 0x20 && c != '\t') {
                if (sb == null) sb = new StringBuilder(s);
                sb.setCharAt(i, '.');
            }
        }
        return sb != null ? sb.toString() : s;
    }
}
