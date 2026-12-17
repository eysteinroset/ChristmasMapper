package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.junit.Test;

public class DiscoveryTest {
    @Test
    public void beacon() {
        Discovery.Found f = Discovery.parse("MC xmaslights 10.0.0.52 -67 livemap 20261020-131500", "10.0.0.52");
        assertEquals("10.0.0.52", f.ip);
        assertEquals("xmaslights", f.host);
        assertEquals(-67, f.rssi);
        assertEquals("livemap", f.fw);
        assertEquals("20261020-131500", f.build);
        // The beacon's own address wins over the packet's source.
        assertEquals("10.0.0.9", Discovery.parse("MC tree 10.0.0.9 -80 livemap dev", "10.0.0.1").ip);
        assertEquals("10.0.0.9", Discovery.parse("MC tree 10.0.0.9", null).ip);
    }

    @Test
    public void versionReplyFromOlderFirmware() {
        Discovery.Found f = Discovery.parse("curtaintest built Oct 13 2026 21:10:05", "10.0.0.60");
        assertEquals("10.0.0.60", f.ip);
        assertEquals("curtaintest", f.fw);
        assertNull(f.build);
        assertNull(f.host);
        assertNull(Discovery.parse("Unknown command 'v'", "10.0.0.61"));
        assertNull(Discovery.parse("MC", "1.2.3.4"));
    }
}
