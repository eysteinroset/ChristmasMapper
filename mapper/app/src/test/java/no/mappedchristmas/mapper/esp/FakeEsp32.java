package no.mappedchristmas.mapper.esp;

import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Base64;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * A simulated ESP32 DevKit behind a USB-serial bridge, for tests on the PC. Strict where the
 * real ROM loader is (or might be), so mistakes in the flasher show up here:
 * <ul>
 * <li>auto-reset circuit: RTS asserted alone = EN low (reset), DTR asserted alone = GPIO0 low;
 *     the chip leaves reset {@link #enDelayNs} after EN rises (the RC on EN) and samples GPIO0 then;</li>
 * <li>baud rates: bytes sent while host and chip disagree arrive as garbage, in both directions;</li>
 * <li>ROM loader: nothing but SYNC until synced, exact payload sizes, FLASH_DATA checksum and
 *     sequence, flash behaves like NOR flash (writing can only clear bits, so a missing erase
 *     corrupts the data), MD5 answered as 32 ASCII hex digits, 4 status bytes;</li>
 * <li>app: a minimal livemap (banner, "Last reset: … | build …", v, st, cfg, wifi, scan).</li>
 * </ul>
 */
public final class FakeEsp32 implements Port {
    // ---- knobs
    public int magic = RomLoader.ESP32_MAGIC;
    public long enDelayNs = 5_000_000L;
    public long appStartNs = 300_000_000L;     // ROM + bootloader + the sketch's delay(500) before the banner
    public boolean autoReset = true;
    public boolean dtrWired = true;            // false: RTS resets, but GPIO0 is never pulled low
    public boolean ignoreBaud;                 // a plain byte pipe (the esptool pty bridge)
    public int maxBaud = 921600;               // faster than this garbles (a marginal adapter)
    /** What the ROM believes its 40 MHz crystal runs at (its 8 MHz RC calibration drifts). */
    public double romXtalHz = 40e6;
    public int corruptSeqOnce = -1;            // FLASH_DATA with this seq fails its checksum once
    public boolean dropFlashDataAnswers;       // never answer FLASH_DATA (a link that dies mid-way)
    public String wifiPassword = "secret";
    public String wifiIp = "10.0.0.77";
    public PrintStream trace;

    public final byte[] flash = new byte[4 << 20];
    public final List<String> requests = new ArrayList<>();
    public int boots, romBoots;

    // ---- state
    enum Mode { RESET, ROM, APP, BRICK }

    private Mode mode = Mode.RESET;
    private int hostBaud = 115200;
    private double devBaud = 115200;          // the chip's real UART rate
    private boolean dtr, rts;
    private long enHighSince;
    private boolean pendingBoot;
    private long bannerAt = -1;                // when the app prints its banner (-1 = not pending)
    private final List<long[]> history = new ArrayList<>();
    private final ByteQueue toHost = new ByteQueue(1 << 20);
    private final Slip.Decoder fromHost = new Slip.Decoder();
    private final StringBuilder lineIn = new StringBuilder();
    private final Random rnd = new Random(7);
    private boolean synced, attached;
    private int jobOffset, jobBlocks, jobBlockSize, jobSeq = -1;
    private String chains = "16:400";
    private String ssid = "Gammelt", ip = "";

    public FakeEsp32() {
        Arrays.fill(flash, (byte) 0xFF);
        history.add(new long[]{0, 0, 0});
    }

    // ---- setup helpers

    /** Plugs in: the chip boots (normally, GPIO0 high), like when the cable is connected. */
    public FakeEsp32 powerOn() {
        boot(Mode.APP);
        return this;
    }

    /** Starts in download mode, already synced or not (the pty bridge for esptool). */
    public FakeEsp32 startInLoader() {
        boot(Mode.ROM);
        toHost.clear();
        return this;
    }

    /** Puts a firmware with this build in the flash (as if installed earlier). */
    public FakeEsp32 withApp(String build) {
        byte[] boot = new byte[4096];
        boot[0] = (byte) 0xE9;
        System.arraycopy(boot, 0, flash, 0x1000, boot.length);
        byte[] app = appImage(build, 50_000);
        System.arraycopy(app, 0, flash, 0x10000, app.length);
        return this;
    }

    public void setChains(String c) {
        chains = c;
    }

    /** A fake app image: 0xE9 header, random body, and the build id where the fake app finds it. */
    public static byte[] appImage(String build, int size) {
        byte[] a = new byte[size];
        new Random(build.hashCode()).nextBytes(a);
        a[0] = (byte) 0xE9;
        byte[] marker = ("MCBUILD=" + build + ";").getBytes(StandardCharsets.US_ASCII);
        System.arraycopy(marker, 0, a, 64, marker.length);
        // Make sure SLIP has something to escape.
        a[100] = (byte) 0xC0;
        a[101] = (byte) 0xDB;
        a[102] = (byte) 0xC0;
        return a;
    }

    public Mode mode() {
        advance();
        return mode;
    }

    public double devBaud() {
        return devBaud;
    }

    // ---- Port

    @Override
    public synchronized void write(byte[] data, int off, int len) {
        advance();
        if (mode == Mode.RESET) return;
        byte[] in = Arrays.copyOfRange(data, off, off + len);
        if (garbled()) junk(in);
        if (mode == Mode.ROM) {
            fromHost.feed(in, 0, in.length);
            for (byte[] f; (f = fromHost.next()) != null; ) handleRom(f);
        } else if (mode == Mode.APP) {
            // Like the UART's RX buffer: what arrives while setup() runs is handled afterwards.
            for (byte b : in) if (lineIn.length() < 2000) lineIn.append((char) (b & 0xFF));
            if (bannerAt < 0) handleBufferedLines();
        }
    }

    private void handleBufferedLines() {
        for (int k; (k = lineIn.indexOf("\n")) >= 0; ) {
            String line = lineIn.substring(0, k).trim();
            lineIn.delete(0, k + 1);
            if (!line.isEmpty()) handleLine(line);
        }
    }

    @Override
    public int read(byte[] buf, int off, int len, int timeoutMs) throws IOException {
        synchronized (this) {
            advance();
        }
        // Wake up in time for a pending boot, so its output arrives while the caller waits.
        int n = toHost.read(buf, off, len, Math.min(timeoutMs, 5));
        if (n > 0 || timeoutMs <= 5) return n;
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (true) {
            synchronized (this) {
                advance();
            }
            long left = (deadline - System.nanoTime()) / 1_000_000L;
            if (left <= 0) return 0;
            n = toHost.read(buf, off, len, (int) Math.min(left, 5));
            if (n > 0) return n;
        }
    }

    @Override
    public void clearInput() {
        toHost.clear();
    }

    @Override
    public synchronized void setBaud(int baud) {
        advance();
        hostBaud = baud;
    }

    @Override
    public synchronized int baud() {
        return hostBaud;
    }

    @Override
    public synchronized void setDtr(boolean on) {
        lines(on, rts);
    }

    @Override
    public synchronized void setDtrRts(boolean newDtr, boolean newRts) {
        lines(newDtr, newRts);
    }

    @Override
    public synchronized void setRts(boolean on) {
        lines(dtr, on);
    }

    // ---- the auto-reset circuit

    private void lines(boolean newDtr, boolean newRts) {
        advance();
        boolean wasReset = enLow();
        dtr = newDtr;
        rts = newRts;
        long now = System.nanoTime();
        history.add(new long[]{now, dtr ? 1 : 0, rts ? 1 : 0});
        boolean inReset = enLow();
        if (!wasReset && inReset) {
            mode = Mode.RESET;
            pendingBoot = false;
        } else if (wasReset && !inReset) {
            enHighSince = now;
            pendingBoot = true;
        }
    }

    private boolean enLow() {
        return autoReset && rts && !(dtr && dtrWired);
    }

    private boolean io0LowAt(long t) {
        if (!autoReset || !dtrWired) return false;
        long[] last = history.get(0);
        for (long[] h : history) if (h[0] <= t) last = h;
        return last[1] == 1 && last[2] == 0;
    }

    private void advance() {
        if (pendingBoot && System.nanoTime() >= enHighSince + enDelayNs) {
            pendingBoot = false;
            boot(io0LowAt(enHighSince + enDelayNs) ? Mode.ROM : Mode.APP);
        }
        if (bannerAt >= 0 && mode == Mode.APP && System.nanoTime() >= bannerAt) {
            bannerAt = -1;
            emit("\r\n=== ChristmasMapper livemap ===\r\n" + configJson() + "\r\nLast reset: power-on | build "
                    + appBuild() + "\r\nWiFi: connecting to \"" + ssid + "\"...\r\n");
            handleBufferedLines();
        }
    }

    private void boot(Mode m) {
        boots++;
        devBaud = 115200;
        synced = false;
        attached = false;
        jobSeq = -1;
        fromHost.reset();
        lineIn.setLength(0);
        mode = m;
        bannerAt = -1;
        String head = "ets Jun  8 2016 00:22:57\r\n\r\nrst:0x1 (POWERON_RESET),boot:";
        if (m == Mode.ROM) {
            romBoots++;
            emit(head + "0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))\r\nwaiting for download\r\n");
            return;
        }
        emit(head + "0x13 (SPI_FAST_FLASH_BOOT)\r\nconfigsip: 0, SPIWP:0xee\r\nmode:DIO, clock div:1\r\n");
        if ((flash[0x1000] & 0xFF) != 0xE9 || (flash[0x10000] & 0xFF) != 0xE9) {
            emit("invalid header: 0xffffffff\r\n");
            mode = Mode.BRICK;
            return;
        }
        bannerAt = System.nanoTime() + appStartNs;     // the app answers nothing before that
    }

    /** The build id in the installed app: the test marker, else a "yyyymmdd-hhmmss" string (real firmware). */
    private String appBuild() {
        String s = new String(flash, 0x10000, 4096, StandardCharsets.ISO_8859_1);
        int k = s.indexOf("MCBUILD=");
        if (k >= 0) return s.substring(k + 8, s.indexOf(';', k));
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("\\x00(\\d{8}-\\d{6})\\x00")
                .matcher(new String(flash, 0x10000, 0x140000, StandardCharsets.ISO_8859_1));
        return m.find() ? m.group(1) : "dev";
    }

    // ---- bytes to the host

    /** Off by more than ~2.5 % (or beyond what the adapter can do), a UART sees garbage. */
    private boolean garbled() {
        return !ignoreBaud && (Math.abs(devBaud - hostBaud) / hostBaud > 0.025 || hostBaud > maxBaud);
    }

    private void junk(byte[] b) {
        for (int i = 0; i < b.length; i++) b[i] = (byte) rnd.nextInt(256);
    }

    private void emit(String s) {
        deliver(s.getBytes(StandardCharsets.UTF_8));
    }

    private void deliver(byte[] b) {
        if (garbled()) junk(b);
        toHost.put(b, 0, b.length);
    }

    /** Drains what the chip sent (the pty bridge). */
    public byte[] takeOutput() throws IOException {
        byte[] buf = new byte[toHost.available()];
        int n = toHost.read(buf, 0, buf.length, 0);
        return Arrays.copyOf(buf, n);
    }

    // ---- ROM loader

    private static final byte[] OK = {0, 0, 0, 0};

    private static byte[] err(int code) {
        return new byte[]{1, (byte) code, 0, 0};
    }

    private void respond(int op, int value, byte[] data) {
        byte[] p = new byte[8 + data.length];
        p[0] = 1;
        p[1] = (byte) op;
        RomLoader.putU16(p, 2, data.length);
        RomLoader.putU32(p, 4, value);
        System.arraycopy(data, 0, p, 8, data.length);
        deliver(Slip.encode(p));
    }

    private void handleRom(byte[] f) {
        if (f.length < 8 || f[0] != 0) return;
        int op = f[1] & 0xFF, size = RomLoader.u16(f, 2), chk = RomLoader.u32(f, 4);
        byte[] d = Arrays.copyOfRange(f, 8, f.length);
        logRequest(op, size, chk, d);
        if (size != d.length) {
            respond(op, 0, err(0x05));
            return;
        }
        if (!synced && op != RomLoader.SYNC) return;     // deaf until synced
        switch (op) {
            case RomLoader.SYNC:
                if (!Arrays.equals(d, RomLoader.SYNC_DATA)) return;
                synced = true;
                for (int i = 0; i < 8; i++) respond(op, 0x20120707, OK);
                return;
            case RomLoader.READ_REG:
                if (d.length != 4) break;
                respond(op, reg(RomLoader.u32(d, 0)), OK);
                return;
            case RomLoader.WRITE_REG:
                if (d.length == 0 || d.length % 16 != 0) break;
                respond(op, 0, OK);
                return;
            case RomLoader.SPI_ATTACH:
                if (d.length != 8 || RomLoader.u32(d, 0) != 0 || RomLoader.u32(d, 4) != 0) break;
                attached = true;
                respond(op, 0, OK);
                return;
            case RomLoader.SPI_SET_PARAMS:
                if (d.length != 24 || RomLoader.u32(d, 0) != 0 || RomLoader.u32(d, 4) != flash.length
                        || RomLoader.u32(d, 8) != 0x10000 || RomLoader.u32(d, 12) != 0x1000
                        || RomLoader.u32(d, 16) != 256 || RomLoader.u32(d, 20) != 0xFFFF) break;
                respond(op, 0, OK);
                return;
            case RomLoader.CHANGE_BAUDRATE: {
                if (d.length != 8 || RomLoader.u32(d, 4) != 0) break;
                long asked = RomLoader.u32(d, 0) & 0xFFFFFFFFL;
                if (asked == 0) break;
                respond(op, 0, OK);                       // still at the old rate
                // The ROM's divider comes from its belief about the crystal; the real crystal is 40 MHz.
                devBaud = asked * 40e6 / romXtalHz;
                return;
            }
            case RomLoader.FLASH_BEGIN: {
                if (d.length != 16) break;               // ESP32 ROM: 4 words, no "encrypted" word
                if (!attached) {
                    respond(op, 0, err(0x06));
                    return;
                }
                int erase = RomLoader.u32(d, 0), blocks = RomLoader.u32(d, 4), bs = RomLoader.u32(d, 8), off = RomLoader.u32(d, 12);
                if (bs != RomLoader.FLASH_BLOCK || blocks != (erase + bs - 1) / bs || off < 0
                        || (long) off + erase > flash.length) break;
                int from = off & ~0xFFF, to = (off + erase + 0xFFF) & ~0xFFF;
                Arrays.fill(flash, from, to, (byte) 0xFF);
                jobOffset = off;
                jobBlocks = blocks;
                jobBlockSize = bs;
                jobSeq = 0;
                respond(op, 0, OK);
                return;
            }
            case RomLoader.FLASH_DATA: {
                if (jobSeq < 0) {
                    respond(op, 0, err(0x06));
                    return;
                }
                if (d.length < 16) break;
                int n = RomLoader.u32(d, 0), seq = RomLoader.u32(d, 4);
                if (n != jobBlockSize || d.length != 16 + n || RomLoader.u32(d, 8) != 0 || RomLoader.u32(d, 12) != 0) break;
                if (seq != jobSeq || seq >= jobBlocks) {
                    respond(op, 0, err(0x06));
                    return;
                }
                if (dropFlashDataAnswers) return;
                if (seq == corruptSeqOnce) {
                    corruptSeqOnce = -1;
                    respond(op, 0, err(0x07));
                    return;
                }
                if (chk != RomLoader.checksum(d, 16, n)) {
                    respond(op, 0, err(0x07));
                    return;
                }
                int at = jobOffset + seq * jobBlockSize;
                for (int i = 0; i < n && at + i < flash.length; i++) flash[at + i] &= d[16 + i];   // NOR flash
                jobSeq++;
                respond(op, 0, OK);
                return;
            }
            case RomLoader.FLASH_END:
                if (d.length != 4) break;
                respond(op, 0, OK);
                if (RomLoader.u32(d, 0) == 0) boot(io0LowAt(System.nanoTime()) ? Mode.ROM : Mode.APP);
                else boot(Mode.APP);
                return;
            case RomLoader.SPI_FLASH_MD5: {
                if (d.length != 16) break;
                int addr = RomLoader.u32(d, 0), n = RomLoader.u32(d, 4);
                byte[] hex = md5(flash, addr, n).getBytes(StandardCharsets.US_ASCII);
                byte[] r = Arrays.copyOf(hex, 36);       // 32 hex digits + 4 status bytes (0)
                respond(op, 0, r);
                return;
            }
            default:
                break;
        }
        respond(op, 0, err(0x05));                        // unknown command / bad payload
    }

    private int reg(int addr) {
        if (addr == RomLoader.CHIP_DETECT_REG) return magic;
        if (addr == 0x3FF40014) return (int) (40_000_000 / devBaud);    // UART_CLKDIV, 40 MHz crystal
        // The ROM's crystal belief = cali * 15625 * ck8m / 40; with ck8m = 64 that is cali * 25000.
        if (addr == RomLoader.RTC_CALI_REG) return (int) Math.round(romXtalHz / 25000) << 7;
        if (addr == RomLoader.EFUSE_BASE + 16) return 0x1200 | 64;     // EFUSE_RD_CK8M_FREQ in bits 0-7
        if (addr == RomLoader.EFUSE_BASE + 4) return 0x12345678;        // MAC low
        if (addr == RomLoader.EFUSE_BASE + 8) return 0x0000ABCD;        // MAC high
        return 0;
    }

    private void logRequest(int op, int size, int chk, byte[] d) {
        String data = d.length <= 40 ? hex(d, 0, d.length) : "sha1:" + sha1(d);
        String s = String.format(Locale.ROOT, "%s size=%d chk=0x%02X %s", RomLoader.name(op), size, chk, data);
        requests.add(s);
        if (trace != null) trace.println(s);
    }

    // ---- the app

    private void handleLine(String line) {
        if (line.equals("v")) {
            int[] t = chainTotals();
            say(String.format(Locale.ROOT, "livemap %s built Oct 20 2026 13:15:00, %d LEDs on %d chains", appBuild(), t[0], t[1]));
        } else if (line.equals("st")) {
            int[] t = chainTotals();
            say("{\"fw\":\"livemap\",\"build\":\"" + appBuild() + "\",\"ssid\":\"" + ssid + "\",\"ip\":\"" + ip
                    + "\",\"rssi\":" + (ip.isEmpty() ? 0 : -67) + ",\"host\":\"xmaslights\",\"uptime\":12,\"reset\":\"power-on\","
                    + configJson().substring(1));
        } else if (line.equals("cfg")) {
            say(configJson());
        } else if (line.startsWith("cfg ")) {
            String c = line.substring(4).trim();
            say("Config saved: " + c + " - restarting");
            chains = c;
            boot(Mode.APP);
        } else if (line.startsWith("wifi ")) {
            String s = null, p = "";
            for (String part : line.substring(5).split(";")) {
                if (part.startsWith("ssid=")) s = new String(Base64.getDecoder().decode(part.substring(5)), StandardCharsets.UTF_8);
                if (part.startsWith("pass=")) p = new String(Base64.getDecoder().decode(part.substring(5)), StandardCharsets.UTF_8);
            }
            if (s == null) {
                say("wifi: ssid missing");
                return;
            }
            ssid = s;
            ip = "";
            say("WiFi: connecting to \"" + s + "\"");
            if (p.equals(wifiPassword)) {
                ip = wifiIp;
                say("WiFi OK: " + ip + "  ->  xmaslights.local");
            } else {
                say("WiFi FAIL: wrong password? (\"" + s + "\")");
            }
        } else if (line.equals("scan")) {
            say("{\"networks\":[{\"ssid\":\"Home\",\"rssi\":-58},{\"ssid\":\"Neighbour\",\"rssi\":-80},"
                    + "{\"ssid\":\"\",\"rssi\":-60},{\"ssid\":\"Home\",\"rssi\":-71}]}");
        } else {
            say("Unknown command '" + line + "'");
        }
    }

    private void say(String s) {
        emit(s + "\r\n");
    }

    private int[] chainTotals() {
        int total = 0, k = 0;
        for (String c : chains.split(",")) {
            String[] pc = c.split(":");
            total += Integer.parseInt(pc[1].trim());
            k++;
        }
        return new int[]{total, k};
    }

    private String configJson() {
        StringBuilder j = new StringBuilder("{\"chains\":[");
        int total = 0;
        String[] cs = chains.split(",");
        for (int i = 0; i < cs.length; i++) {
            String[] pc = cs[i].split(":");
            if (i > 0) j.append(',');
            j.append("{\"pin\":").append(pc[0].trim()).append(",\"n\":").append(pc[1].trim()).append('}');
            total += Integer.parseInt(pc[1].trim());
        }
        return j.append("],\"total\":").append(total).append(",\"max\":1600,\"max_chains\":8,")
                .append("\"pins\":[16,17,18,19,21,22,23,25,26,27,32,33,13,14]}").toString();
    }

    // ---- helpers

    static String md5(byte[] b, int off, int len) {
        try {
            MessageDigest md = MessageDigest.getInstance("MD5");
            md.update(b, off, len);
            return hex(md.digest(), 0, 16);
        } catch (Exception e) {
            throw new IllegalStateException(e);
        }
    }

    static String sha1(byte[] b) {
        try {
            return hex(MessageDigest.getInstance("SHA-1").digest(b), 0, 20).substring(0, 16);
        } catch (Exception e) {
            throw new IllegalStateException(e);
        }
    }

    static String hex(byte[] b, int off, int len) {
        StringBuilder sb = new StringBuilder();
        for (int i = off; i < off + len; i++) sb.append(String.format(Locale.ROOT, "%02x", b[i] & 0xFF));
        return sb.toString();
    }
}
