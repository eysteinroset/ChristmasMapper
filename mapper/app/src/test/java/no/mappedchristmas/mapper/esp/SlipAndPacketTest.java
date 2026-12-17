package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

/** SLIP framing and the ROM loader's packets, against byte vectors from Espressif's protocol docs. */
public class SlipAndPacketTest {
    static byte[] hex(String s) {
        s = s.replaceAll("\\s", "");
        byte[] b = new byte[s.length() / 2];
        for (int i = 0; i < b.length; i++) b[i] = (byte) Integer.parseInt(s.substring(2 * i, 2 * i + 2), 16);
        return b;
    }

    @Test
    public void syncRequestMatchesTheDocs() {
        // esptool docs, "Tracing esptool serial communications": the 46 bytes of a SYNC on the wire.
        byte[] expected = hex("c000082400000000 0007071220555555 5555555555555555 5555555555555555"
                + "5555555555555555 5555555555c0");
        byte[] wire = Slip.encode(RomLoader.request(RomLoader.SYNC, RomLoader.SYNC_DATA, 0));
        assertEquals(46, wire.length);
        assertArrayEquals(expected, wire);
    }

    @Test
    public void readRegRequestMatchesTheDocs() {
        // "Write 14 bytes: c0000a04000000000000100040c0" = READ_REG 0x40001000.
        byte[] wire = Slip.encode(RomLoader.request(RomLoader.READ_REG, RomLoader.words(RomLoader.CHIP_DETECT_REG), 0));
        assertArrayEquals(hex("c0000a04000000000000100040c0"), wire);
    }

    @Test
    public void backToBackSyncRepliesFromTheDocsDecode() {
        // The ROM's answer to a SYNC: several frames, each "C0 … C0", glued together.
        byte[] stream = hex("c0 0108040007071220 00000000c0c00108 0400070712200000 0000c0c001080400"
                + "0707122000000000 c0c0010804000707 122000000000c0");
        Slip.Decoder d = new Slip.Decoder();
        d.feed(stream, 0, stream.length);
        int n = 0;
        for (byte[] f; (f = d.next()) != null; n++) assertArrayEquals(hex("010804000707122000000000"), f);
        assertEquals(4, n);
    }

    @Test
    public void escapesBothSpecialBytes() {
        byte[] p = {0x01, (byte) 0xC0, 0x02, (byte) 0xDB, 0x03, (byte) 0xDB, (byte) 0xDC};
        byte[] wire = Slip.encode(p);
        assertArrayEquals(hex("c0 01 dbdc 02 dbdd 03 dbdd dc c0"), wire);
        Slip.Decoder d = new Slip.Decoder();
        d.feed(wire, 0, wire.length);
        assertArrayEquals(p, d.next());
        assertNull(d.next());
    }

    @Test
    public void roundTripsRandomPacketsFedInPieces() {
        Random r = new Random(3);
        Slip.Decoder d = new Slip.Decoder();
        for (int k = 0; k < 200; k++) {
            byte[] p = new byte[1 + r.nextInt(1100)];
            r.nextBytes(p);
            byte[] wire = Slip.encode(p);
            for (int i = 0; i < wire.length; ) {          // arbitrary USB packet boundaries
                int n = Math.min(wire.length - i, 1 + r.nextInt(64));
                d.feed(wire, i, n);
                i += n;
            }
            assertArrayEquals(p, d.next());
        }
    }

    @Test
    public void textOutsideFramesIsKeptAndAStrayEndCostsAtMostOneFrame() {
        Slip.Decoder d = new Slip.Decoder();
        byte[] boot = "rst:0x1 (POWERON_RESET),boot:0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))\r\nwaiting for download\r\n"
                .getBytes();
        d.feed(boot, 0, boot.length);
        assertTrue(d.takeText().contains("waiting for download"));
        // Garbage with a stray C0, then three good frames.
        byte[] junk = hex("41 c0 42 43");
        d.feed(junk, 0, junk.length);
        byte[] a = Slip.encode(new byte[]{1, 1}), b = Slip.encode(new byte[]{2, 2}), c = Slip.encode(new byte[]{3, 3});
        d.feed(a, 0, a.length);
        d.feed(b, 0, b.length);
        d.feed(c, 0, c.length);
        int good = 0;
        for (byte[] f; (f = d.next()) != null; ) if (f.length == 2 && f[0] == f[1] && f[0] >= 1 && f[0] <= 3) good++;
        assertTrue("got " + good, good >= 2);
    }

    @Test
    public void invalidEscapeDropsOnlyThatFrame() {
        Slip.Decoder d = new Slip.Decoder();
        byte[] bad = hex("c0 01 db 99 02 c0");
        byte[] good = Slip.encode(new byte[]{7, 8, 9});
        d.feed(bad, 0, bad.length);
        d.feed(good, 0, good.length);
        assertArrayEquals(new byte[]{7, 8, 9}, d.next());
        assertEquals(1, d.badFrames());
    }

    @Test
    public void checksumIsSeedXorData() {
        assertEquals(0xEF, RomLoader.checksum(new byte[0], 0, 0));
        assertEquals(0xEF ^ 0x12 ^ 0x34 ^ 0xFF, RomLoader.checksum(new byte[]{0x12, 0x34, (byte) 0xFF}, 0, 3));
        byte[] ff = new byte[1024];
        java.util.Arrays.fill(ff, (byte) 0xFF);
        assertEquals(0xEF, RomLoader.checksum(ff, 0, ff.length));     // an even number of 0xFF cancels out
    }

    @Test
    public void flashPayloadLayouts() {
        // FLASH_BEGIN for a 24992-byte bootloader at 0x1000: erase size, 25 blocks of 0x400, offset.
        assertArrayEquals(hex("a0610000 19000000 00040000 00100000"), RomLoader.words(24992, 25, 0x400, 0x1000));
        // SPI_SET_PARAMS for 4 MiB: id 0, size, 64 KiB block, 4 KiB sector, 256 page, 0xFFFF mask.
        assertArrayEquals(hex("00000000 00004000 00000100 00100000 00010000 ffff0000"),
                RomLoader.words(0, 4 << 20, 64 * 1024, 4 * 1024, 256, 0xFFFF));
        // FLASH_DATA: size, seq, 0, 0, data; the request header carries the checksum.
        byte[] block = new byte[RomLoader.FLASH_BLOCK];
        block[0] = 0x5A;
        byte[] payload = RomLoader.flashDataPayload(7, block);
        assertEquals(16 + 1024, payload.length);
        assertArrayEquals(hex("00040000 07000000 00000000 00000000 5a"), java.util.Arrays.copyOf(payload, 17));
        byte[] req = RomLoader.request(RomLoader.FLASH_DATA, payload, RomLoader.checksum(block, 0, block.length));
        assertArrayEquals(hex("00 03 1004 b5000000"), java.util.Arrays.copyOf(req, 8));   // 0xEF ^ 0x5A = 0xB5
    }
}
