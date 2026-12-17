package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

public class BoardInfoTest {
    @Test
    public void versionLines() {
        BoardInfo b = BoardInfo.fromVersion("livemap 20261020-131500 built Oct 20 2026 13:15:00, 1600 LEDs on 4 chains");
        assertNotNull(b);
        assertEquals("livemap", b.fw);
        assertEquals("20261020-131500", b.build);
        assertEquals("Oct 20 2026 13:15:00", b.builtAt);
        assertEquals(1600, b.total);

        BoardInfo old = BoardInfo.fromVersion("curtaintest built Oct 13 2026 21:10:05");
        assertNotNull(old);
        assertEquals("curtaintest", old.fw);
        assertNull(old.build);
        assertEquals("Oct 13 2026 21:10:05", old.builtAt);

        BoardInfo dev = BoardInfo.fromVersion("livemap dev built Oct  8 2026 10:00:00, 400 LEDs on 1 chain");
        assertEquals("dev", dev.build);
        assertEquals(400, dev.total);

        assertNull(BoardInfo.fromVersion("WiFi OK: 10.0.0.52  ->  xmaslights.local"));
        assertNull(BoardInfo.fromVersion("Unknown command 'x'"));
        assertTrue(BoardInfo.VERSION_REPLY.matcher("livemap 20261020-131500 built Oct 20 2026").find());
        assertFalse(BoardInfo.VERSION_REPLY.matcher("Last reset: power-on | build 1").find());
    }

    @Test
    public void statusJson() {
        BoardInfo b = new BoardInfo();
        b.applyStatus("{\"fw\":\"livemap\",\"build\":\"20261020-131500\",\"ssid\":\"Home \\\"5G\\\"\",\"ip\":\"10.0.0.52\","
                + "\"rssi\":-67,\"host\":\"xmaslights\",\"uptime\":40,\"reset\":\"power-on\",\"chains\":[{\"pin\":16,\"n\":400},"
                + "{\"pin\":17,\"n\":400}],\"total\":800,\"max\":1600}");
        assertEquals("livemap", b.fw);
        assertEquals("Home \"5G\"", b.ssid);
        assertEquals("10.0.0.52", b.ip);
        assertEquals(-67, b.rssi);
        assertTrue(b.wifiConnected());
        assertArrayEquals(new int[]{16, 17}, b.pins);
        assertArrayEquals(new int[]{400, 400}, b.counts);
        assertEquals(800, b.total);
        assertEquals(1600, b.max);
        assertTrue(b.sameChains(new int[]{16, 17}, new int[]{400, 400}));
        assertFalse(b.sameChains(new int[]{16, 17}, new int[]{400, 399}));
    }

    @Test
    public void usablePinsFromStatus() {
        BoardInfo b = new BoardInfo();
        b.applyStatus("{\"fw\":\"livemap\",\"build\":\"20261020-144619\",\"ssid\":\"\",\"ip\":\"\",\"rssi\":0,"
                + "\"host\":\"xmaslights\",\"uptime\":3,\"reset\":\"power-on\",\"chains\":[{\"pin\":16,\"n\":400}],"
                + "\"total\":400,\"max\":1600,\"max_chains\":8,\"pins\":[16,17,18,19,21,22,23,25,26,27,32,33,13,14]}");
        assertArrayEquals(new int[]{16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 13, 14}, b.usablePins);
        assertEquals(8, b.maxChains);
        assertFalse(b.wifiConnected());
        BoardInfo old = new BoardInfo();
        old.applyConfig("{\"chains\":[{\"pin\":16,\"n\":400}],\"total\":400,\"max\":1600}");
        assertEquals(0, old.usablePins.length);
    }

    @Test
    public void statusWithoutClosingBraceStillParses() {
        // MappedNet::statusJson() leaves the brace open for the sketch to append to.
        BoardInfo b = new BoardInfo();
        b.applyStatus("{\"fw\":\"livemap\",\"build\":\"20261020-131500\",\"ssid\":\"Home\",\"ip\":\"\",\"rssi\":0,"
                + "\"host\":\"xmaslights\",\"uptime\":3,\"reset\":\"power-on\"");
        assertTrue(b.statusKnown);
        assertEquals("20261020-131500", b.build);
        assertFalse(b.wifiConnected());
        assertFalse(b.chainsKnown);
    }

    @Test
    public void brokenJsonFallsBackToFields() {
        BoardInfo b = new BoardInfo();
        b.applyStatus("noise {\"fw\":\"livemap\",\"build\":\"20261020-131500\",\"ssid\":\"Home\",\"ip\":\"10.0.0.5\",\"rssi\":-81,"
                + "\"reset\":\"power-o,\"chains\":[{\"pin\":16,\"n\":400},{\"pin\":17,\"n\":300}],\"total\":700");
        assertEquals("livemap", b.fw);
        assertEquals("10.0.0.5", b.ip);
        assertEquals(-81, b.rssi);
        assertArrayEquals(new int[]{16, 17}, b.pins);
        assertArrayEquals(new int[]{400, 300}, b.counts);
    }

    @Test
    public void configJson() {
        BoardInfo b = new BoardInfo();
        b.applyConfig("{\"chains\":[{\"pin\":16,\"n\":400},{\"pin\":17,\"n\":400},{\"pin\":18,\"n\":400},{\"pin\":19,\"n\":400}],"
                + "\"total\":1600,\"max\":1600}");
        assertArrayEquals(new int[]{16, 17, 18, 19}, b.pins);
        assertEquals(1600, b.chainTotal());
        assertEquals("16:400,17:400,18:400,19:400", BoardInfo.chainsText(b.pins, b.counts));
    }

    @Test
    public void scanKeepsTheStrongestOfEachNameAndDropsHidden() {
        List<BoardInfo.Network> n = BoardInfo.parseScan("{\"networks\":[{\"ssid\":\"Neighbour\",\"rssi\":-80},"
                + "{\"ssid\":\"Home\",\"rssi\":-71},{\"ssid\":\"\",\"rssi\":-50},{\"ssid\":\"Home\",\"rssi\":-58}]}");
        assertEquals(2, n.size());
        assertEquals("Home", n.get(0).ssid);
        assertEquals(-58, n.get(0).rssi);
        assertEquals("Neighbour", n.get(1).ssid);
        assertTrue(BoardInfo.parseScan("{\"networks\":[]}").isEmpty());
        assertTrue(BoardInfo.parseScan("garbage").isEmpty());
    }
}
