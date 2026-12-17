package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Assume;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicLong;

/** The whole flashing job against the simulated ESP32. */
public class EspFlasherTest {
    static final String OLD = "20261001-080000", NEW = "20261020-131500";

    static final class Recorder implements EspFlasher.Listener {
        final List<EspFlasher.Phase> phases = new ArrayList<>();
        final List<String> log = new ArrayList<>();
        final AtomicLong done = new AtomicLong(), total = new AtomicLong();
        Runnable onProgress;

        @Override
        public void phase(EspFlasher.Phase p) {
            if (phases.isEmpty() || phases.get(phases.size() - 1) != p) phases.add(p);
        }

        @Override
        public void progress(long d, long t) {
            done.set(d);
            total.set(t);
            if (onProgress != null) onProgress.run();
        }

        @Override
        public void log(String line) {
            log.add(line);
        }
    }

    private static void assertFlashHolds(FakeEsp32 esp, FirmwareBundle b) {
        for (FirmwareBundle.Region r : b.regions) {
            byte[] got = Arrays.copyOfRange(esp.flash, r.offset, r.offset + r.data.length);
            assertArrayEquals("region " + r, r.data, got);
        }
    }

    @Test
    public void updatesARunningBoard() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        Arrays.fill(esp.flash, 0x9000, 0xE000, (byte) 0x42);        // an old configuration in NVS
        FirmwareBundle b = FirmwareBundleTest.bundle(NEW, NEW, 300_000);
        Recorder rec = new Recorder();
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(b);

        assertEquals(NEW, r.build);
        assertEquals(921600, r.baud);
        assertEquals("ab:cd:12:34:56:78", r.mac);
        assertFlashHolds(esp, b);
        for (int i = 0x9000; i < 0xE000; i++) assertEquals((byte) 0xFF, esp.flash[i]);   // NVS wiped
        assertEquals(FakeEsp32.Mode.APP, esp.mode());
        assertEquals(115200, esp.baud());
        assertEquals(b.totalBytes(), rec.done.get());
        assertEquals(b.totalBytes(), rec.total.get());
        assertEquals(Arrays.asList(EspFlasher.Phase.BOOTLOADER, EspFlasher.Phase.CONNECTING, EspFlasher.Phase.BAUD,
                EspFlasher.Phase.ERASE, EspFlasher.Phase.WRITE, EspFlasher.Phase.ERASE, EspFlasher.Phase.WRITE,
                EspFlasher.Phase.ERASE, EspFlasher.Phase.WRITE, EspFlasher.Phase.ERASE, EspFlasher.Phase.WRITE,
                EspFlasher.Phase.ERASE, EspFlasher.Phase.WRITE, EspFlasher.Phase.VERIFY, EspFlasher.Phase.RESTART,
                EspFlasher.Phase.DONE), rec.phases);
        // The order of business with the ROM.
        List<String> ops = new ArrayList<>();
        for (String q : esp.requests) {
            String op = q.substring(0, q.indexOf(' '));
            if (!op.equals("FLASH_DATA") && !op.equals("SYNC") && !op.equals("READ_REG")) ops.add(op);
        }
        assertEquals(Arrays.asList("CHANGE_BAUDRATE", "SPI_ATTACH", "SPI_SET_PARAMS", "FLASH_BEGIN", "FLASH_BEGIN",
                "FLASH_BEGIN", "FLASH_BEGIN", "FLASH_BEGIN", "SPI_FLASH_MD5", "SPI_FLASH_MD5", "SPI_FLASH_MD5",
                "SPI_FLASH_MD5", "SPI_FLASH_MD5", "FLASH_END"), ops);
    }

    /** The bundle tools/fw.sh put into the app (if any): it must parse, flash and report its own build. */
    @Test
    public void flashesTheBundleInTheApp() throws Exception {
        File dir = new File("src/main/assets/firmware");
        Assume.assumeTrue("no firmware bundled in the app (tools/fw.sh bundle livemap)",
                new File(dir, "manifest.json").exists() && new File(dir, "bootloader.bin").exists()
                        && new File(dir, "partitions.bin").exists() && new File(dir, "boot_app0.bin").exists()
                        && new File(dir, "app.bin").exists());
        String manifest = new String(Files.readAllBytes(new File(dir, "manifest.json").toPath()), StandardCharsets.UTF_8);
        FirmwareBundle b = FirmwareBundle.parse(manifest, name -> Files.readAllBytes(new File(dir, name).toPath()));
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        EspFlasher.Result r = new EspFlasher(esp, new Recorder()).flash(b);
        assertEquals(b.build, r.build);
        assertFlashHolds(esp, b);
    }

    @Test
    public void bringsUpAnEmptyBoard() throws Exception {
        FakeEsp32 esp = new FakeEsp32().powerOn();                // blank flash: "invalid header" loop
        FirmwareBundle b = FirmwareBundleTest.bundle(NEW, NEW, 100_000);
        EspFlasher.Result r = new EspFlasher(esp, new Recorder()).flash(b);
        assertEquals(NEW, r.build);
        assertFlashHolds(esp, b);
    }

    @Test
    public void bigEnCapacitorNeedsTheLongHold() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.enDelayNs = 300_000_000L;                              // GPIO0 sampled 300 ms after EN rises
        Recorder rec = new Recorder();
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
        assertEquals(NEW, r.build);
        assertTrue(rec.log.toString(), rec.log.toString().contains("Bootloader answered (reset, 550 ms)"));
    }

    @Test
    public void boardWithoutAutoResetInManualDownloadMode() throws Exception {
        // No DTR/RTS wiring: the user held BOOT and pressed EN. FLASH_END must reboot it afterwards.
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).startInLoader();
        esp.autoReset = false;
        Recorder rec = new Recorder();
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
        assertEquals(NEW, r.build);
        assertTrue(rec.log.toString().contains("Bootloader answered (no reset)"));
    }

    @Test
    public void boardWithoutAutoResetRunningItsAppCannotBeReached() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.autoReset = false;
        EspFlasher f = new EspFlasher(esp, new Recorder());
        f.setStrategies(0, 1);
        try {
            f.flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.NO_BOOTLOADER, e.kind);
        }
    }

    @Test
    public void fastEnNeedsBothLinesInOneTransfer() throws Exception {
        // A board whose EN rises at once (small capacitor) only enters the bootloader when GPIO0 is
        // already low as EN is released: the lines must change together. One at a time (what the
        // phone's USB stack does with two separate requests) boots the app instead – the real
        // DevKit on 2026-10-20 failed twice that way.
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.enDelayNs = 0;
        EspFlasher f = new EspFlasher(esp, new Recorder());
        f.setStrategies(3, 4);
        try {
            f.flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.NO_BOOTLOADER, e.kind);
            assertTrue(e.detail, e.detail.contains("booted normally"));
        }
        esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.enDelayNs = 0;
        Recorder rec = new Recorder();
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
        assertEquals(NEW, r.build);
        assertTrue(rec.log.toString(), rec.log.toString().contains("Bootloader answered (reset, 50 ms)"));
    }

    @Test
    public void autoResetThatBootsNormallyIsReported() throws Exception {
        // EN is reset, but GPIO0 never goes low (DTR not wired): the boot line says so.
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.dtrWired = false;
        EspFlasher f = new EspFlasher(esp, new Recorder());
        f.setStrategies(1);
        try {
            f.flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.NO_BOOTLOADER, e.kind);
            assertTrue(e.detail, e.detail.contains("booted normally"));
        }
    }

    @Test
    public void correctsTheRomsCrystalDrift() throws Exception {
        // The ROM thinks its crystal runs 3.75 % fast: asking for 921600 would give 888289 baud.
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.romXtalHz = 41.5e6;
        Recorder rec = new Recorder();
        FirmwareBundle b = FirmwareBundleTest.bundle(NEW, NEW, 50_000);
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(b);
        assertEquals(921600, r.baud);      // uncorrected, 921600 and 460800 would both fail (3.6 % off)
        assertTrue(rec.log.toString(), rec.log.toString().contains("asking for 956160 to get 921600"));
        assertFlashHolds(esp, b);
    }

    @Test
    public void romBaudCorrection() {
        assertEquals(921600, RomLoader.romBaudFor(921600, 40e6));
        assertEquals(956160, RomLoader.romBaudFor(921600, 41.5e6));
        assertEquals(898560, RomLoader.romBaudFor(921600, 39e6));
        assertEquals(921600, RomLoader.romBaudFor(921600, 26e6));
        assertEquals(921600, RomLoader.romBaudFor(921600, 0));        // implausible: no correction
        assertEquals(921600, RomLoader.romBaudFor(921600, 55e6));
    }

    @Test
    public void refusesOtherChips() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.magic = 0x00000009;                                    // ESP32-S3
        try {
            new EspFlasher(esp, new Recorder()).flash(FirmwareBundleTest.bundle(NEW, NEW, 20_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.WRONG_CHIP, e.kind);
            assertEquals("ESP32-S3", e.detail);
        }
        for (String q : esp.requests) assertTrue(q, !q.startsWith("FLASH_"));   // nothing written
        // Not left in the ROM loader: back at 115200 and reset into its own firmware.
        Thread.sleep(30);
        assertEquals(115200, esp.baud());
        assertEquals(FakeEsp32.Mode.APP, esp.mode());
    }

    @Test
    public void repeatsABlockWithABadChecksum() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.corruptSeqOnce = 5;
        Recorder rec = new Recorder();
        FirmwareBundle b = FirmwareBundleTest.bundle(NEW, NEW, 50_000);
        new EspFlasher(esp, rec).flash(b);
        assertFlashHolds(esp, b);
        assertTrue(rec.log.toString().contains("Block 5"));
    }

    @Test
    public void fallsBackToASlowerBaudRate() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        esp.maxBaud = 460800;                                      // the adapter cannot do 921600
        Recorder rec = new Recorder();
        FirmwareBundle b = FirmwareBundleTest.bundle(NEW, NEW, 50_000);
        EspFlasher.Result r = new EspFlasher(esp, rec).flash(b);
        assertEquals(460800, r.baud);
        assertFlashHolds(esp, b);
        assertTrue(rec.log.toString().contains("starting over at 460800"));
    }

    @Test
    public void noticesAFirmwareThatReportsAnotherBuild() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        try {
            new EspFlasher(esp, new Recorder()).flash(FirmwareBundleTest.bundle(NEW, "20261019-000000", 20_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.WRONG_BUILD, e.kind);
            assertEquals("20261019-000000", e.detail);
        }
    }

    @Test
    public void canBeCancelled() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        Recorder rec = new Recorder();
        EspFlasher f = new EspFlasher(esp, rec);
        rec.onProgress = () -> {
            if (rec.done.get() > 100_000) f.cancel();
        };
        try {
            f.flash(FirmwareBundleTest.bundle(NEW, NEW, 300_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.CANCELLED, e.kind);
        }
    }

    @Test
    public void aClosedPortIsAUsbError() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp(OLD).powerOn();
        Port dying = new Port() {
            int writes;

            @Override
            public void write(byte[] data, int off, int len) throws IOException {
                if (++writes > 40) throw new PortClosedException("USB gone");
                esp.write(data, off, len);
            }

            @Override
            public int read(byte[] buf, int off, int len, int timeoutMs) throws IOException {
                return esp.read(buf, off, len, timeoutMs);
            }

            @Override
            public void clearInput() {
                esp.clearInput();
            }

            @Override
            public void setBaud(int baud) {
                esp.setBaud(baud);
            }

            @Override
            public int baud() {
                return esp.baud();
            }

            @Override
            public void setDtr(boolean on) {
                esp.setDtr(on);
            }

            @Override
            public void setRts(boolean on) {
                esp.setRts(on);
            }
        };
        try {
            new EspFlasher(dying, new Recorder()).flash(FirmwareBundleTest.bundle(NEW, NEW, 300_000));
            fail();
        } catch (FlashException e) {
            assertEquals(FlashException.Kind.USB, e.kind);
        }
    }
}
