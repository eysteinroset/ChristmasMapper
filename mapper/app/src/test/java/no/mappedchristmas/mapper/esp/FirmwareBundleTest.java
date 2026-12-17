package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Assume;
import org.junit.Test;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.Random;

public class FirmwareBundleTest {
    static final String MANIFEST = "{\"name\":\"livemap\",\"chip\":\"esp32\",\"build\":\"%s\",\"flash_size\":\"4MB\",\n"
            + " \"parts\":[{\"offset\":4096,\"file\":\"bootloader.bin\"},{\"offset\":32768,\"file\":\"partitions.bin\"},\n"
            + "          {\"offset\":57344,\"file\":\"boot_app0.bin\"},{\"offset\":65536,\"file\":\"app.bin\"}],\n"
            + " \"erase\":[{\"offset\":36864,\"size\":20480}]}";

    /** The files of a bundle like tools/fw.sh makes, with synthetic contents. */
    static Map<String, byte[]> files(String appBuild, int appSize) {
        Random r = new Random(11);
        Map<String, byte[]> f = new HashMap<>();
        byte[] boot = new byte[24992];
        r.nextBytes(boot);
        boot[0] = (byte) 0xE9;
        byte[] parts = new byte[3072];
        Arrays.fill(parts, (byte) 0xFF);
        parts[0] = (byte) 0xAA;
        parts[1] = 0x50;
        byte[] bootApp0 = new byte[8192];
        Arrays.fill(bootApp0, (byte) 0xFF);
        bootApp0[0] = 1;
        f.put("bootloader.bin", boot);
        f.put("partitions.bin", parts);
        f.put("boot_app0.bin", bootApp0);
        f.put("app.bin", FakeEsp32.appImage(appBuild, appSize));
        return f;
    }

    static FirmwareBundle bundle(String build, String appBuild, int appSize) throws IOException {
        Map<String, byte[]> f = files(appBuild, appSize);
        return FirmwareBundle.parse(String.format(MANIFEST, build), name -> {
            byte[] b = f.get(name);
            if (b == null) throw new FileNotFoundException(name);
            return b;
        });
    }

    @Test
    public void parsesTheBundleFormat() throws IOException {
        FirmwareBundle b = bundle("20261020-131500", "20261020-131500", 1_099_553);
        assertEquals("livemap", b.name);
        assertEquals("20261020-131500", b.build);
        assertEquals(4 << 20, b.flashSize);
        assertEquals(5, b.regions.size());
        int[] offsets = {0x1000, 0x8000, 0x9000, 0xE000, 0x10000};
        for (int i = 0; i < offsets.length; i++) assertEquals(offsets[i], b.regions.get(i).offset);
        FirmwareBundle.Region nvs = b.regions.get(2);
        assertTrue(nvs.isErase());
        assertEquals(20480, nvs.data.length);
        for (byte x : nvs.data) assertEquals((byte) 0xFF, x);
        // The app is padded to 4 bytes with 0xFF, like esptool does.
        FirmwareBundle.Region app = b.regions.get(4);
        assertEquals(1_099_556, app.data.length);
        assertEquals((byte) 0xFF, app.data[app.data.length - 1]);
        assertEquals(FirmwareBundle.md5(app.data), app.md5);
        assertEquals(24992 + 3072 + 20480 + 8192 + 1_099_556, b.totalBytes());
    }

    @Test
    public void rejectsWhatWouldBreakTheBoard() {
        Map<String, byte[]> f = files("x", 1000);
        FirmwareBundle.Loader ok = f::get;
        String good = String.format(MANIFEST, "x");
        expectBad(good.replace("\"chip\":\"esp32\"", "\"chip\":\"esp32s3\""), ok, "not a classic");
        expectBad(good.replace("\"offset\":32768", "\"offset\":32000"), ok, "sector");
        expectBad(good.replace("\"size\":20480", "\"size\":20000"), ok, "whole sectors");
        expectBad(good.replace("\"offset\":36864", "\"offset\":32768"), ok, "overlaps");
        expectBad(good.replace("\"flash_size\":\"4MB\"", "\"flash_size\":\"3MB\""), ok, "flash size");
        Map<String, byte[]> big = files("x", 5000);
        expectBad(good.replace("\"offset\":65536", "\"offset\":4190208"), big::get, "does not fit");
        expectBad(good.replace("app.bin", "../app.bin"), ok, "bad file name");
        expectBad(good, name -> {
            throw new FileNotFoundException(name);
        }, "bootloader.bin");
        Map<String, byte[]> noMagic = files("x", 1000);
        noMagic.get("bootloader.bin")[0] = 0;
        expectBad(good, noMagic::get, "bootloader image");
        Map<String, byte[]> noTable = files("x", 1000);
        noTable.get("partitions.bin")[0] = 0;
        expectBad(good, noTable::get, "partition table");
        expectBad("{\"name\":\"x\"", ok, "manifest");
    }

    private static void expectBad(String manifest, FirmwareBundle.Loader loader, String reason) {
        try {
            FirmwareBundle.parse(manifest, loader);
            fail("accepted: " + reason);
        } catch (IOException e) {
            assertTrue(e.getMessage() + " should mention " + reason, e.getMessage().contains(reason));
        }
    }

    /** The real build output, if the firmware has been built on this machine. */
    @Test
    public void acceptsTheRealLivemapBuild() throws IOException {
        File dir = new File("../../firmware/livemap/build/esp32.esp32.esp32");
        Assume.assumeTrue("no livemap build here", new File(dir, "livemap.ino.bin").exists());
        Map<String, File> f = new HashMap<>();
        f.put("bootloader.bin", new File(dir, "livemap.ino.bootloader.bin"));
        f.put("partitions.bin", new File(dir, "livemap.ino.partitions.bin"));
        f.put("boot_app0.bin", new File(dir, "boot_app0.bin"));
        f.put("app.bin", new File(dir, "livemap.ino.bin"));
        FirmwareBundle b = FirmwareBundle.parse(String.format(MANIFEST, "real"), name -> Files.readAllBytes(f.get(name).toPath()));
        assertEquals(5, b.regions.size());
        assertFalse(b.regions.get(0).isErase());
        // The bootloader header already says DIO, 80 MHz, 4 MB (nothing to patch).
        assertEquals(0x02, b.regions.get(0).data[2]);
        assertEquals(0x2F, b.regions.get(0).data[3] & 0xFF);
    }
}
