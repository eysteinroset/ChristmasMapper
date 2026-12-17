package no.mappedchristmas.mapper.esp;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Locale;

/**
 * The serial protocol of the ESP32's built-in ROM bootloader ("download mode"), implemented from
 * Espressif's protocol description (esptool docs, "Serial Protocol"). No stub loader: the ROM
 * itself can change the baud rate, erase, write and MD5-check the flash, which is all we need.
 *
 * Request:  0x00, op, size (u16), checksum (u32), data[size]      all little-endian, SLIP framed
 * Response: 0x01, op, size (u16), value (u32), data[size]; the ESP32 ROM ends data with 4 status
 *           bytes: status (0 = ok), error code, 2 reserved.
 */
public final class RomLoader {
    // Commands.
    public static final int FLASH_BEGIN = 0x02, FLASH_DATA = 0x03, FLASH_END = 0x04, SYNC = 0x08,
            WRITE_REG = 0x09, READ_REG = 0x0A, SPI_SET_PARAMS = 0x0B, SPI_ATTACH = 0x0D,
            CHANGE_BAUDRATE = 0x0F, SPI_FLASH_MD5 = 0x13;

    /** The ESP32 (classic) value of the chip-detect word at 0x40001000 (start of its ROM). */
    public static final int CHIP_DETECT_REG = 0x40001000;
    public static final int ESP32_MAGIC = 0x00F01D83;
    public static final int EFUSE_BASE = 0x3FF5A000;   // ESP32 EFUSE_BLK0_RDATA0
    /** RTC calibration result of the internal 8 MHz oscillator against the crystal (bits 7..31). */
    public static final int RTC_CALI_REG = 0x3FF5F06C;
    public static final int FLASH_BLOCK = 0x400;       // the ROM loader's data packet size
    public static final int CHECKSUM_SEED = 0xEF;

    public static final int SYNC_TIMEOUT_MS = 100;
    public static final int DEFAULT_TIMEOUT_MS = 3000;
    private static final int ERASE_MS_PER_MB = 30_000;   // the ROM erases the whole region up front
    private static final int MD5_MS_PER_MB = 8_000;

    static final byte[] SYNC_DATA = new byte[36];

    static {
        SYNC_DATA[0] = 0x07;
        SYNC_DATA[1] = 0x07;
        SYNC_DATA[2] = 0x12;
        SYNC_DATA[3] = 0x20;
        Arrays.fill(SYNC_DATA, 4, 36, (byte) 0x55);
    }

    /** No (matching) response in time. */
    public static class TimeoutException extends IOException {
        public final int op;

        TimeoutException(int op, int ms) {
            super(String.format(Locale.ROOT, "no response to %s within %d ms", name(op), ms));
            this.op = op;
        }
    }

    /** The ROM answered with a failure status. */
    public static class StatusException extends IOException {
        public final int op, error;

        StatusException(int op, int error) {
            super(String.format(Locale.ROOT, "%s failed: ROM error 0x%02X (%s)", name(op), error, errorText(error)));
            this.op = op;
            this.error = error;
        }
    }

    public static final class Response {
        public final int op, value;
        public final byte[] data;

        Response(int op, int value, byte[] data) {
            this.op = op;
            this.value = value;
            this.data = data;
        }
    }

    private final Port port;
    private final Slip.Decoder slip = new Slip.Decoder();
    private final byte[] rx = new byte[2048];
    private final StringBuilder seenText = new StringBuilder();

    public RomLoader(Port port) {
        this.port = port;
    }

    // ---- packets (static, so they can be checked against known bytes)

    /** The unframed request packet. */
    public static byte[] request(int op, byte[] data, int checksum) {
        byte[] p = new byte[8 + data.length];
        p[0] = 0x00;
        p[1] = (byte) op;
        putU16(p, 2, data.length);
        putU32(p, 4, checksum);
        System.arraycopy(data, 0, p, 8, data.length);
        return p;
    }

    /** 0xEF xor every byte: the checksum of FLASH_DATA (over the data to write, not the 16-byte header). */
    public static int checksum(byte[] data, int off, int len) {
        int c = CHECKSUM_SEED;
        for (int i = off; i < off + len; i++) c ^= data[i] & 0xFF;
        return c;
    }

    public static byte[] words(int... w) {
        byte[] b = new byte[4 * w.length];
        for (int i = 0; i < w.length; i++) putU32(b, 4 * i, w[i]);
        return b;
    }

    /** FLASH_DATA payload: size, seq, 0, 0, then the block (already padded to the block size). */
    public static byte[] flashDataPayload(int seq, byte[] block) {
        byte[] p = new byte[16 + block.length];
        putU32(p, 0, block.length);
        putU32(p, 4, seq);
        System.arraycopy(block, 0, p, 16, block.length);
        return p;
    }

    // ---- transport

    /** Forgets everything received so far (port and decoder). */
    public void flushInput() {
        port.clearInput();
        slip.reset();
    }

    /** Text seen outside SLIP frames (boot messages) since the last call. */
    public String takeText() {
        seenText.append(slip.takeText());
        String s = seenText.toString();
        seenText.setLength(0);
        return s;
    }

    /** Reads whatever arrives within ms (to catch the boot message), without waiting for a frame. */
    public void collect(int ms) throws IOException {
        long end = System.nanoTime() + ms * 1_000_000L;
        while (true) {
            int left = (int) ((end - System.nanoTime()) / 1_000_000L);
            if (left <= 0) return;
            int n = port.read(rx, 0, rx.length, left);
            if (n > 0) slip.feed(rx, 0, n);
        }
    }

    /** Sends a request (op >= 0) and returns the first response with the same op. */
    public Response command(int op, byte[] data, int checksum, int timeoutMs) throws IOException {
        if (op >= 0) port.write(Slip.encode(request(op, data, checksum)));
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (true) {
            byte[] p = readFrame(deadline);
            if (p == null) throw new TimeoutException(op, timeoutMs);
            if (p.length < 8 || p[0] != 0x01) continue;              // not a response
            int rop = p[1] & 0xFF;
            if (op >= 0 && rop != op) continue;                       // stale (e.g. extra SYNC replies)
            int size = u16(p, 2);
            byte[] body = Arrays.copyOfRange(p, 8, Math.min(p.length, 8 + size));
            return new Response(rop, u32(p, 4), body);
        }
    }

    /**
     * A command whose response ends with status bytes after respLen bytes of payload. Throws if
     * the status says failure; returns the response with data cut to the payload.
     */
    public Response check(int op, byte[] data, int checksum, int respLen, int timeoutMs) throws IOException {
        Response r = command(op, data, checksum, timeoutMs);
        if (r.data.length < respLen + 2) {
            if (r.data.length >= 2 && r.data[0] != 0) throw new StatusException(op, r.data[1] & 0xFF);
            throw new IOException(name(op) + ": short response (" + r.data.length + " bytes)");
        }
        if (r.data[respLen] != 0) throw new StatusException(op, r.data[respLen + 1] & 0xFF);
        return new Response(r.op, r.value, Arrays.copyOf(r.data, respLen));
    }

    private byte[] readFrame(long deadline) throws IOException {
        while (true) {
            byte[] f = slip.next();
            if (f != null) return f;
            long left = (deadline - System.nanoTime()) / 1_000_000L;
            if (left <= 0) return null;
            int n = port.read(rx, 0, rx.length, (int) Math.min(left, Integer.MAX_VALUE));
            if (n > 0) slip.feed(rx, 0, n);
        }
    }

    // ---- commands

    /**
     * One SYNC. The ROM answers a SYNC with several identical responses; the extras are read
     * and dropped here so they do not pile up.
     */
    public void sync() throws IOException {
        command(SYNC, SYNC_DATA, 0, SYNC_TIMEOUT_MS);
        drainFrames(60);
    }

    /** Reads and drops frames until ms pass without one. */
    public void drainFrames(int ms) throws IOException {
        while (true) {
            long deadline = System.nanoTime() + ms * 1_000_000L;
            if (readFrame(deadline) == null) return;
        }
    }

    public int readReg(int addr) throws IOException {
        return check(READ_REG, words(addr), 0, 0, DEFAULT_TIMEOUT_MS).value;
    }

    /**
     * What the ROM believes the crystal frequency is (Hz). The ESP32 ROM derives it at boot from
     * the internal 8 MHz RC oscillator (factory value in eFuse word 4, bits 0-7) and its calibration
     * against the crystal (RTC_CALI_REG), and that oscillator drifts. CHANGE_BAUDRATE divides this
     * belief by the requested rate, so a belief that is 3 % off gives a baud rate 3 % off, which is
     * too much at 921600. esptool reads the same two values to correct for it.
     */
    public double romCrystalHz() throws IOException {
        long cali = (readReg(RTC_CALI_REG) >>> 7) & 0x01FFFFFF;
        int ck8m = readReg(EFUSE_BASE + 4 * 4) & 0xFF;
        return cali * 15625.0 * ck8m / 40.0;
    }

    /**
     * The rate to ask the ROM for so that the real rate becomes {@code baud}: the ROM computes
     * divider = belief / asked, the real rate is crystal / divider. Falls back to baud itself when
     * the belief looks implausible (more than 20 % away from a 40 or 26 MHz crystal).
     */
    public static int romBaudFor(int baud, double romCrystalHz) {
        double real = romCrystalHz > 33e6 ? 40e6 : 26e6;
        double ratio = romCrystalHz / real;
        if (!(ratio > 0.8 && ratio < 1.2)) return baud;
        return (int) Math.floor(baud * romCrystalHz / real);
    }

    /**
     * Tells the ROM to switch (asking for {@code romBaud}, see {@link #romBaudFor}); its reply still
     * comes at the old rate, then the port follows to {@code baud}.
     */
    public void changeBaud(int baud, int romBaud) throws IOException {
        command(CHANGE_BAUDRATE, words(romBaud, 0), 0, DEFAULT_TIMEOUT_MS);   // 0 = "talking to the ROM"
        port.setBaud(baud);
        sleep(50);              // whatever arrives while both sides switch is garbage
        flushInput();
    }

    /** Enables the default SPI flash pins (the ROM loader needs this before any flash command). */
    public void spiAttach() throws IOException {
        check(SPI_ATTACH, words(0, 0), 0, 0, DEFAULT_TIMEOUT_MS);   // ROM: 2nd word = legacy flag 0
    }

    public void spiSetParams(int flashSize) throws IOException {
        // id, total size, block 64 KiB, sector 4 KiB, page 256, status mask
        check(SPI_SET_PARAMS, words(0, flashSize, 64 * 1024, 4 * 1024, 256, 0xFFFF), 0, 0, DEFAULT_TIMEOUT_MS);
    }

    /** Erases [offset, offset + size) (rounded out to 4 KiB sectors by the ROM) and opens a write. */
    public void flashBegin(int size, int offset) throws IOException {
        int blocks = (size + FLASH_BLOCK - 1) / FLASH_BLOCK;
        check(FLASH_BEGIN, words(size, blocks, FLASH_BLOCK, offset), 0, 0, perMb(ERASE_MS_PER_MB, size));
    }

    /** One block; block.length must be FLASH_BLOCK (pad the last one with 0xFF). */
    public void flashData(int seq, byte[] block) throws IOException {
        check(FLASH_DATA, flashDataPayload(seq, block), checksum(block, 0, block.length), 0, DEFAULT_TIMEOUT_MS);
    }

    /** Leaves the loader: reboot (true) or jump to the app (false). No reply is required. */
    public void flashEnd(boolean reboot) throws IOException {
        port.write(Slip.encode(request(FLASH_END, words(reboot ? 0 : 1), 0)));
    }

    /** MD5 of a flash region as 32 lower-case hex digits (the ROM answers in ASCII). */
    public String flashMd5(int offset, int size) throws IOException {
        byte[] r = check(SPI_FLASH_MD5, words(offset, size, 0, 0), 0, 32, perMb(MD5_MS_PER_MB, size)).data;
        return new String(r, StandardCharsets.US_ASCII).toLowerCase(Locale.ROOT);
    }

    // ---- helpers

    static int perMb(int msPerMb, int size) {
        return (int) Math.max(DEFAULT_TIMEOUT_MS, (long) msPerMb * size / 1_000_000L);
    }

    static void putU16(byte[] b, int off, int v) {
        b[off] = (byte) v;
        b[off + 1] = (byte) (v >>> 8);
    }

    static void putU32(byte[] b, int off, int v) {
        b[off] = (byte) v;
        b[off + 1] = (byte) (v >>> 8);
        b[off + 2] = (byte) (v >>> 16);
        b[off + 3] = (byte) (v >>> 24);
    }

    static int u16(byte[] b, int off) {
        return (b[off] & 0xFF) | (b[off + 1] & 0xFF) << 8;
    }

    static int u32(byte[] b, int off) {
        return (b[off] & 0xFF) | (b[off + 1] & 0xFF) << 8 | (b[off + 2] & 0xFF) << 16 | (b[off + 3] & 0xFF) << 24;
    }

    static void sleep(int ms) throws IOException {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new java.io.InterruptedIOException("interrupted");
        }
    }

    public static String name(int op) {
        switch (op) {
            case FLASH_BEGIN: return "FLASH_BEGIN";
            case FLASH_DATA: return "FLASH_DATA";
            case FLASH_END: return "FLASH_END";
            case SYNC: return "SYNC";
            case WRITE_REG: return "WRITE_REG";
            case READ_REG: return "READ_REG";
            case SPI_SET_PARAMS: return "SPI_SET_PARAMS";
            case SPI_ATTACH: return "SPI_ATTACH";
            case CHANGE_BAUDRATE: return "CHANGE_BAUDRATE";
            case SPI_FLASH_MD5: return "SPI_FLASH_MD5";
            case -1: return "response";
            default: return String.format(Locale.ROOT, "op 0x%02X", op);
        }
    }

    public static String errorText(int e) {
        switch (e) {
            case 0x01: return "invalid parameter";
            case 0x02: return "out of memory";
            case 0x03: return "send failed";
            case 0x04: return "receive failed";
            case 0x05: return "invalid message";
            case 0x06: return "command failed";
            case 0x07: return "checksum error";
            case 0x08: return "flash write error";
            case 0x09: return "flash read error";
            case 0x0A: return "flash read length error";
            case 0x0B: return "deflate error";
            default: return "unknown";
        }
    }

    /** What the chip-detect word says, for the error message when it is not a classic ESP32. */
    public static String chipName(int magic) {
        switch (magic) {
            case ESP32_MAGIC: return "ESP32";
            case 0xFFF0C101: return "ESP8266";
            case 0x000007C6: return "ESP32-S2";
            case 0x00000009: return "ESP32-S3";
            case 0x6921506F: case 0x1B31506F: case 0x4881606F: case 0x4361606F: return "ESP32-C3";
            case 0x6F51306F: case 0x7C41A06F: return "ESP32-C2";
            default: return String.format(Locale.ROOT, "unknown chip 0x%08X", magic);
        }
    }
}
