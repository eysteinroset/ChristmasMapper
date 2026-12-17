package no.mappedchristmas.mapper;

import android.util.Log;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

/**
 * Streams the live drawing to the controller (livemap "draw", UDP 4212, no replies). The phone's
 * canvas is the truth: changed blocks go out at most every 20 ms, and every block is sent again
 * each second so a lost packet heals itself. Packet: "DP" slot(u8) 0 offset(u16 LE) count(u16 LE)
 * count x 6 bytes (r g b type a b, see firmware/livemap/paint.h); slot 0 is the live canvas.
 * {@link #playBook} uploads saved drawings as book pages (slots 1..) and starts the flip book.
 */
final class DrawSender {
    private static final String TAG = "DrawSender";
    static final int PORT = 4212;
    private static final int BLOCK = 200;          // LEDs per packet: 1208 bytes
    private static final int CELL = PaintNative.CELL, HEAD = 8;
    private static final long FRAME_MS = 20, REFRESH_MS = 1000;

    private final String host;
    private final byte[] rgb;                      // the canvas cells, index id-1
    private final boolean[] dirty;
    private final Thread thread;
    private volatile boolean running = true;

    DrawSender(String host, int leds) {
        this.host = host;
        rgb = new byte[CELL * leds];
        dirty = new boolean[(leds + BLOCK - 1) / BLOCK];
        thread = new Thread(this::loop, "draw");
        thread.start();
    }

    void set(int id, int colour, int meta) {
        int i = id - 1;
        if (i < 0 || CELL * i >= rgb.length) return;
        synchronized (rgb) {
            cell(rgb, i, colour, meta);
            dirty[i / BLOCK] = true;
        }
    }

    private static void cell(byte[] cells, int i, int colour, int meta) {
        cells[CELL * i] = (byte) (colour >> 16);
        cells[CELL * i + 1] = (byte) (colour >> 8);
        cells[CELL * i + 2] = (byte) colour;
        cells[CELL * i + 3] = (byte) (meta >> 16);
        cells[CELL * i + 4] = (byte) (meta >> 8);
        cells[CELL * i + 5] = (byte) meta;
    }

    private static int packet(byte[] pkt, int slot, byte[] cells, int off, int n) {
        pkt[0] = 'D';
        pkt[1] = 'P';
        pkt[2] = (byte) slot;
        pkt[3] = 0;
        pkt[4] = (byte) off;
        pkt[5] = (byte) (off >> 8);
        pkt[6] = (byte) n;
        pkt[7] = (byte) (n >> 8);
        System.arraycopy(cells, CELL * off, pkt, HEAD, CELL * n);
        return HEAD + CELL * n;
    }

    /**
     * Uploads the pages ({rgb, meta} by id - 1) as book pages 1.. and starts the book, sec seconds per page.
     * Blocking (call off the UI thread, with no live sender running). Null = it plays, else what went wrong.
     */
    static String playBook(String host, int leds, java.util.List<int[][]> pages, int sec) {
        byte[] pkt = new byte[HEAD + CELL * BLOCK];
        try (DatagramSocket sock = new DatagramSocket()) {
            InetAddress addr = InetAddress.getByName(host);
            for (int k = 0; k < pages.size(); k++) {
                byte[] cells = new byte[CELL * leds];
                int[] rgb = pages.get(k)[0], meta = pages.get(k)[1];
                for (int i = 0; i < leds && i < rgb.length; i++) cell(cells, i, rgb[i], i < meta.length ? meta[i] : 0);
                java.util.zip.CRC32 crc = new java.util.zip.CRC32();
                crc.update(cells);
                String want = String.format("crc=%08x", crc.getValue()), reply = null;
                for (int attempt = 0; attempt < 4; attempt++) {
                    for (int round = 0; round < 2; round++) {
                        for (int off = 0; off < leds; off += BLOCK) {
                            int len = packet(pkt, k + 1, cells, off, Math.min(BLOCK, leds - off));
                            sock.send(new DatagramPacket(pkt, len, addr, PORT));
                            Thread.sleep(12);
                        }
                    }
                    Thread.sleep(60);
                    reply = Udp.sendSync(host, "page " + (k + 1), 3);
                    if (reply != null && reply.contains(" ok ") && reply.contains(want)) break;
                    Log.w(TAG, "page " + (k + 1) + ": " + reply + " (want " + want + ")");
                    reply = reply == null ? null : "";
                }
                if (reply == null) return "no reply";
                if (reply.isEmpty()) return "page " + (k + 1);
            }
            String r = Udp.sendSync(host, "book " + pages.size() + " " + sec, 4);
            return r != null && r.startsWith("book n=") ? null : String.valueOf(r);
        } catch (InterruptedException e) {
            return "interrupted";
        } catch (Exception e) {
            return String.valueOf(e.getMessage());
        }
    }

    void clear() {
        synchronized (rgb) {
            java.util.Arrays.fill(rgb, (byte) 0);
            java.util.Arrays.fill(dirty, true);
        }
    }

    void close() {
        running = false;
        thread.interrupt();
    }

    private void loop() {
        long lastRefresh = 0;
        byte[] pkt = new byte[HEAD + CELL * BLOCK];
        try (DatagramSocket sock = new DatagramSocket()) {
            InetAddress addr = InetAddress.getByName(host);
            while (running) {
                long now = System.currentTimeMillis();
                boolean all = now - lastRefresh >= REFRESH_MS;
                if (all) lastRefresh = now;
                int leds = rgb.length / CELL;
                for (int b = 0; b < dirty.length; b++) {
                    int off = b * BLOCK, n = Math.min(BLOCK, leds - off), len;
                    synchronized (rgb) {
                        if (!all && !dirty[b]) continue;
                        dirty[b] = false;
                        len = packet(pkt, 0, rgb, off, n);
                    }
                    try {
                        sock.send(new DatagramPacket(pkt, len, addr, PORT));
                    } catch (Exception e) {
                        Log.w(TAG, "send: " + e.getMessage());
                    }
                }
                Thread.sleep(FRAME_MS);
            }
        } catch (InterruptedException ignored) {
        } catch (Exception e) {
            Log.w(TAG, "stopped: " + e);
        }
    }
}
