package no.mappedchristmas.mapper.esp;

import java.io.IOException;
import java.io.InterruptedIOException;
import java.util.Arrays;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Writes a {@link FirmwareBundle} to a classic ESP32 through its ROM bootloader:
 *
 * <ol>
 * <li>reset into download mode with DTR/RTS (several timings, like esptool; first a plain SYNC
 *     in case the chip is in download mode already – e.g. BOOT held while pressing EN);</li>
 * <li>SYNC, check that the chip is an ESP32 (chip-detect word at 0x40001000);</li>
 * <li>switch to a fast baud rate and prove it works with a register read;</li>
 * <li>SPI_ATTACH, SPI_SET_PARAMS, then per region FLASH_BEGIN (the ROM erases) + 1 KiB FLASH_DATA blocks;</li>
 * <li>MD5 of every region read back by the ROM and compared;</li>
 * <li>reboot (FLASH_END "reboot" plus an RTS reset pulse), back to 115200, and wait for the
 *     firmware's banner and its build id.</li>
 * </ol>
 *
 * If the link fails at a fast rate the whole job starts over at the next slower one
 * (921600 → 460800 → 115200). Runs on the caller's thread; {@link #cancel()} from any thread.
 */
public final class EspFlasher {
    public enum Phase { BOOTLOADER, CONNECTING, BAUD, ERASE, WRITE, VERIFY, RESTART, DONE }

    public interface Listener {
        void phase(Phase phase);

        /** Bytes written so far of all regions, out of total. */
        void progress(long done, long total);

        void log(String line);
    }

    public static final class Result {
        public final int baud;
        public final long millis;
        public final String mac, build;

        Result(int baud, long millis, String mac, String build) {
            this.baud = baud;
            this.millis = millis;
            this.mac = mac;
            this.build = build;
        }
    }

    public static final int ROM_BAUD = 115200;
    static final int[] BAUDS = {921600, 460800, ROM_BAUD};
    private static final int BLOCK_ATTEMPTS = 3;
    private static final int BOOT_WAIT_MS = 12_000;
    /** The firmware's first line ("=== ChristmasMapper livemap ==="). */
    public static final Pattern BANNER = Pattern.compile("=== ChristmasMapper (\\S+) ===");
    /** MappedNet's second line: "Last reset: power-on | build 20261020-131500". */
    public static final Pattern BUILD_LINE = Pattern.compile("Last reset:.*\\|\\s*build\\s+(\\S+)");

    // Reset strategies: 0 = none (maybe in download mode already), then the classic DTR/RTS
    // sequence with a short and a long hold of GPIO0 (big EN capacitors), in both orders of the
    // middle step (through "both asserted" or through "both released").
    private static final int[] STRATEGIES = {0, 1, 2, 3, 4, 1, 2, 3, 4};
    private int[] strategies = STRATEGIES;

    private final Port port;
    private final RomLoader rom;
    private final Listener listener;
    private volatile boolean cancelled;
    private int[] bauds = BAUDS;

    public EspFlasher(Port port, Listener listener) {
        this.port = port;
        this.rom = new RomLoader(port);
        this.listener = listener;
    }

    /** Only for tests: other rates to try. */
    void setBauds(int... bauds) {
        this.bauds = bauds;
    }

    /** Only for tests: fewer reset strategies (a failing connect takes ~10 s with all of them). */
    void setStrategies(int... s) {
        this.strategies = s;
    }

    public void cancel() {
        cancelled = true;
    }

    public Result flash(FirmwareBundle bundle) throws FlashException {
        long t0 = System.nanoTime();
        for (int i = 0; ; i++) {
            try {
                return attempt(bundle, bauds[i], t0);
            } catch (FlashException e) {
                if (!e.retry || cancelled || i == bauds.length - 1) {
                    leaveLoader(e);
                    throw e;
                }
                log("Failed at " + bauds[i] + " baud (" + e.getMessage() + "), starting over at " + bauds[i + 1]);
            }
        }
    }

    /**
     * After a failure the chip may sit in its ROM loader at a fast rate: back to 115200 and a
     * reset, so the board runs whatever it has and the text protocol works again.
     */
    private void leaveLoader(FlashException e) {
        if (e.kind == FlashException.Kind.USB || e.kind == FlashException.Kind.NO_BOOT
                || e.kind == FlashException.Kind.WRONG_BUILD) return;
        try {
            port.setBaud(ROM_BAUD);
            hardReset(port);
            port.clearInput();
        } catch (IOException ignored) {
            // the port is gone; nothing to tidy up
        }
    }

    private Result attempt(FirmwareBundle bundle, int baud, long t0) throws FlashException {
        try {
            port.setBaud(ROM_BAUD);
            phase(Phase.BOOTLOADER);
            enterBootloader();

            phase(Phase.CONNECTING);
            int magic = rom.readReg(RomLoader.CHIP_DETECT_REG);
            if (magic != RomLoader.ESP32_MAGIC) {
                log(String.format(Locale.ROOT, "Chip detect 0x%08X = %s", magic, RomLoader.chipName(magic)));
                throw new FlashException(FlashException.Kind.WRONG_CHIP, RomLoader.chipName(magic));
            }
            String mac = readMac();
            log("ESP32 found" + (mac != null ? ", MAC " + mac : ""));

            if (baud != ROM_BAUD) {
                phase(Phase.BAUD);
                int romBaud = baud;
                try {
                    double belief = rom.romCrystalHz();
                    romBaud = RomLoader.romBaudFor(baud, belief);
                    log(String.format(Locale.ROOT, "ROM crystal estimate %.2f MHz: asking for %d to get %d baud",
                            belief / 1e6, romBaud, baud));
                } catch (RomLoader.TimeoutException | RomLoader.StatusException e) {
                    log("No crystal estimate (" + e.getMessage() + "), asking for " + baud);
                }
                rom.changeBaud(baud, romBaud);
                // Prove the new rate before trusting the flash to it.
                int again = readRegRetry(RomLoader.CHIP_DETECT_REG);
                if (again != magic) throw new IOException(String.format(Locale.ROOT, "%d baud: read back 0x%08X", baud, again));
                log("Baud " + baud);
            }

            rom.spiAttach();
            rom.spiSetParams(bundle.flashSize);
            write(bundle);
            verify(bundle);

            phase(Phase.RESTART);
            String build = restart(bundle);
            phase(Phase.DONE);
            long ms = (System.nanoTime() - t0) / 1_000_000L;
            log(String.format(Locale.ROOT, "Done in %.1f s at %d baud", ms / 1000.0, baud));
            return new Result(baud, ms, mac, build);
        } catch (FlashException e) {
            throw e;
        } catch (PortClosedException e) {
            throw new FlashException(FlashException.Kind.USB, e.getMessage(), false, e);
        } catch (IOException e) {
            if (cancelled || e instanceof InterruptedIOException)
                throw new FlashException(FlashException.Kind.CANCELLED, e.getMessage(), false, e);
            // Timeouts, error statuses, garbled answers: often the baud rate; start over slower.
            throw new FlashException(FlashException.Kind.LINK, e.getMessage(), true, e);
        }
    }

    // ---- 1. download mode

    private void enterBootloader() throws IOException, FlashException {
        String bootLog = "";
        for (int strategy : strategies) {
            checkCancel();
            rom.flushInput();
            if (strategy != 0) reset(strategy);
            rom.collect(strategy == 0 ? 0 : 40);       // the ROM prints its boot line right away
            String text = rom.takeText().trim();
            if (!text.isEmpty()) {
                bootLog = text;
                log("Boot: " + oneLine(text));
            }
            int tries = strategy == 0 ? 2 : 5;
            for (int i = 0; i < tries; i++) {
                checkCancel();
                try {
                    rom.flushInput();
                    rom.sync();
                    log("Bootloader answered (" + strategyName(strategy) + ")");
                    return;
                } catch (RomLoader.TimeoutException e) {
                    RomLoader.sleep(50);
                }
            }
        }
        String why = bootLog.contains("boot:0x") && !bootLog.contains("DOWNLOAD")
                ? "the chip booted normally: GPIO0 was not held low (no auto-reset?)"
                : bootLog.contains("DOWNLOAD") ? "in download mode, but no answer to SYNC"
                : "no answer";
        throw new FlashException(FlashException.Kind.NO_BOOTLOADER, why);
    }

    /**
     * The auto-reset circuit: RTS asserted = EN low (reset), DTR asserted = GPIO0 low, both asserted =
     * neither. Leaving reset must happen with GPIO0 already low, so both lines change in one USB
     * transfer (strategies 1–2). Strategies 3–4 change them one at a time, which only works when the
     * board's EN capacitor holds the reset long enough (esptool's classic sequence).
     */
    private void reset(int strategy) throws IOException {
        int hold = strategy == 1 || strategy == 3 ? 50 : 550;
        port.setDtrRts(false, true);         // GPIO0 high, EN low: in reset
        RomLoader.sleep(100);
        if (strategy <= 2) {
            port.setDtrRts(true, false);     // GPIO0 low and EN high at once → download mode
        } else {
            port.setDtr(true);               // both asserted: EN already released here...
            port.setRts(false);              // ...and GPIO0 low only now
        }
        RomLoader.sleep(hold);
        port.setDtrRts(false, false);        // release GPIO0
    }

    private static String strategyName(int s) {
        switch (s) {
            case 0: return "no reset";
            case 1: return "reset, 50 ms";
            case 2: return "reset, 550 ms";
            case 3: return "reset, 50 ms, one line at a time";
            default: return "reset, 550 ms, one line at a time";
        }
    }

    /** A plain reset into the firmware (RTS pulse with GPIO0 released). */
    public static void hardReset(Port port) throws IOException {
        port.setDtrRts(false, true);
        RomLoader.sleep(100);
        port.setDtrRts(false, false);
    }

    // ---- 2. chip

    private String readMac() {
        try {
            int w1 = rom.readReg(RomLoader.EFUSE_BASE + 4), w2 = rom.readReg(RomLoader.EFUSE_BASE + 8);
            return String.format(Locale.ROOT, "%02x:%02x:%02x:%02x:%02x:%02x", (w2 >>> 8) & 0xFF, w2 & 0xFF,
                    (w1 >>> 24) & 0xFF, (w1 >>> 16) & 0xFF, (w1 >>> 8) & 0xFF, w1 & 0xFF);
        } catch (IOException e) {
            return null;
        }
    }

    private int readRegRetry(int addr) throws IOException {
        try {
            return rom.readReg(addr);
        } catch (RomLoader.TimeoutException e) {
            rom.flushInput();
            return rom.readReg(addr);
        }
    }

    // ---- 3. write and verify

    private void write(FirmwareBundle bundle) throws IOException, FlashException {
        long total = bundle.totalBytes(), done = 0;
        listener.progress(0, total);
        byte[] block = new byte[RomLoader.FLASH_BLOCK];
        for (FirmwareBundle.Region r : bundle.regions) {
            checkCancel();
            phase(Phase.ERASE);
            long t = System.nanoTime();
            rom.flashBegin(r.data.length, r.offset);
            log(String.format(Locale.ROOT, "%s: erased in %.1f s", r, (System.nanoTime() - t) / 1e9));
            phase(Phase.WRITE);
            int blocks = (r.data.length + RomLoader.FLASH_BLOCK - 1) / RomLoader.FLASH_BLOCK;
            for (int seq = 0; seq < blocks; seq++) {
                checkCancel();
                int from = seq * RomLoader.FLASH_BLOCK, n = Math.min(RomLoader.FLASH_BLOCK, r.data.length - from);
                System.arraycopy(r.data, from, block, 0, n);
                Arrays.fill(block, n, block.length, (byte) 0xFF);
                writeBlock(seq, block);
                done += n;
                listener.progress(done, total);
            }
        }
    }

    private void writeBlock(int seq, byte[] block) throws IOException {
        for (int attempt = 1; ; attempt++) {
            try {
                rom.flashData(seq, block);
                return;
            } catch (RomLoader.TimeoutException | RomLoader.StatusException e) {
                if (attempt >= BLOCK_ATTEMPTS) throw e;
                log("Block " + seq + ": " + e.getMessage() + ", trying again");
                rom.drainFrames(100);        // a late answer must not count for the repeat
            }
        }
    }

    private void verify(FirmwareBundle bundle) throws IOException, FlashException {
        phase(Phase.VERIFY);
        for (FirmwareBundle.Region r : bundle.regions) {
            checkCancel();
            String md5 = rom.flashMd5(r.offset, r.data.length);
            if (!md5.equals(r.md5)) {
                throw new FlashException(FlashException.Kind.VERIFY,
                        r + ": MD5 " + md5 + ", expected " + r.md5, true, null);
            }
        }
        log("MD5 of all " + bundle.regions.size() + " regions OK");
    }

    // ---- 4. restart into the new firmware

    /** Returns the build the firmware reports (null if it does not say). */
    private String restart(FirmwareBundle bundle) throws IOException, FlashException {
        try {
            rom.flashEnd(true);     // the ROM reboots itself: enough on boards without auto-reset
            RomLoader.sleep(20);
        } catch (IOException e) {
            log("FLASH_END: " + e.getMessage());
        }
        port.setBaud(ROM_BAUD);
        hardReset(port);
        port.clearInput();
        EspLink link = new EspLink(port);
        link.setListener((line, out) -> log((out ? "> " : "< ") + line));
        long deadline = System.nanoTime() + BOOT_WAIT_MS * 1_000_000L;
        boolean banner = false;
        String build = null;
        while (System.nanoTime() < deadline && !(banner && build != null)) {
            checkCancel();
            String line = link.readLine(Math.max(1, (deadline - System.nanoTime()) / 1_000_000L));
            if (line == null) break;
            if (BANNER.matcher(line).find()) banner = true;
            Matcher m = BUILD_LINE.matcher(line);
            if (m.find()) build = m.group(1);
            if (line.contains("waiting for download"))
                throw new FlashException(FlashException.Kind.NO_BOOT, "started in download mode again (GPIO0 held low?)");
        }
        if (!banner) throw new FlashException(FlashException.Kind.NO_BOOT, "no banner within " + BOOT_WAIT_MS / 1000 + " s");
        if (build == null) {
            // Older MappedNet: ask. setup() may still be waiting for WiFi (up to 10 s).
            long until = System.nanoTime() + 12_000_000_000L;
            while (System.nanoTime() < until) {
                checkCancel();
                if (link.request("v", BoardInfo.VERSION_REPLY, 1500) != null) {
                    BoardInfo b = BoardInfo.fromVersion(link.lastLine());
                    if (b != null) build = b.build;
                    break;
                }
            }
        }
        if (build != null && !build.equals(bundle.build))
            throw new FlashException(FlashException.Kind.WRONG_BUILD, build);
        log("Firmware started: " + bundle.name + (build != null ? " " + build : ""));
        return build;
    }

    // ---- helpers

    private void phase(Phase p) {
        listener.phase(p);
    }

    private void log(String s) {
        listener.log(s);
    }

    private void checkCancel() throws FlashException {
        if (cancelled) throw new FlashException(FlashException.Kind.CANCELLED, null);
    }

    private static String oneLine(String s) {
        String t = s.replace('\r', ' ').replace('\n', ' ').replaceAll("\\s+", " ").trim();
        return t.length() > 160 ? t.substring(0, 160) + "…" : t;
    }

}
