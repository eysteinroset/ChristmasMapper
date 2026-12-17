package no.mappedchristmas.mapper.esp;

import java.io.ByteArrayOutputStream;
import java.util.ArrayDeque;

/**
 * SLIP framing as the ESP32 ROM loader uses it (RFC 1055 style): a frame starts and ends with
 * 0xC0; inside, 0xC0 is sent as 0xDB 0xDC and 0xDB as 0xDB 0xDD.
 */
public final class Slip {
    public static final int END = 0xC0, ESC = 0xDB, ESC_END = 0xDC, ESC_ESC = 0xDD;

    private Slip() {}

    public static byte[] encode(byte[] packet) {
        ByteArrayOutputStream out = new ByteArrayOutputStream(packet.length + 16);
        out.write(END);
        for (byte b : packet) {
            int v = b & 0xFF;
            if (v == END) {
                out.write(ESC);
                out.write(ESC_END);
            } else if (v == ESC) {
                out.write(ESC);
                out.write(ESC_ESC);
            } else {
                out.write(v);
            }
        }
        out.write(END);
        return out.toByteArray();
    }

    /**
     * Turns a byte stream back into frames. Bytes outside frames (e.g. the ROM's boot messages,
     * or text from a running app) are kept as text for diagnostics. An empty frame ("C0 C0", the
     * end of one frame and the start of the next) is not a frame: the second C0 opens a new one,
     * so one stray C0 costs at most one frame instead of shifting every frame after it.
     */
    public static final class Decoder {
        private static final int MAX_FRAME = 70_000;   // > 64 KiB data + header
        private static final int MAX_TEXT = 4096;

        private final ArrayDeque<byte[]> frames = new ArrayDeque<>();
        private final ByteArrayOutputStream cur = new ByteArrayOutputStream(1100);
        private final StringBuilder text = new StringBuilder();
        private boolean inFrame, escaped;
        private int badFrames;

        public void feed(byte[] buf, int off, int len) {
            for (int i = off; i < off + len; i++) feed(buf[i] & 0xFF);
        }

        private void feed(int v) {
            if (!inFrame) {
                if (v == END) {
                    inFrame = true;
                    escaped = false;
                    cur.reset();
                } else if (text.length() < MAX_TEXT) {
                    text.append(v >= 0x20 && v < 0x7F || v == '\n' || v == '\r' ? (char) v : '.');
                }
                return;
            }
            if (escaped) {
                escaped = false;
                if (v == ESC_END) cur.write(END);
                else if (v == ESC_ESC) cur.write(ESC);
                else {                     // invalid escape: drop this frame, resync on the next C0
                    badFrames++;
                    inFrame = false;
                }
                return;
            }
            if (v == END) {
                if (cur.size() == 0) return;          // "C0 C0": this C0 starts the frame
                frames.add(cur.toByteArray());
                cur.reset();
                inFrame = false;
            } else if (v == ESC) {
                escaped = true;
            } else {
                cur.write(v);
                if (cur.size() > MAX_FRAME) {          // garbage, not a frame
                    badFrames++;
                    inFrame = false;
                    cur.reset();
                }
            }
        }

        /** The next complete frame, or null. */
        public byte[] next() {
            return frames.poll();
        }

        /** Text seen outside frames since the last call. */
        public String takeText() {
            String s = text.toString();
            text.setLength(0);
            return s;
        }

        public int badFrames() {
            return badFrames;
        }

        public void reset() {
            frames.clear();
            cur.reset();
            text.setLength(0);
            inFrame = false;
            escaped = false;
        }
    }
}
