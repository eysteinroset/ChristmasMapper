package no.mappedchristmas.mapper.esp;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Base64;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** The text protocol against the simulated firmware: what the setup guide does over USB. */
public class EspLinkTest {
    @Test
    public void bootThenIdentify() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp("20261020-131500").powerOn();
        EspLink link = new EspLink(esp);
        List<String> log = new ArrayList<>();
        link.setListener((line, out) -> log.add((out ? "> " : "< ") + line));

        assertNotNull(link.waitFor(EspFlasher.BANNER, 1000));
        Matcher m = link.waitFor(EspFlasher.BUILD_LINE, 1000);
        assertEquals("20261020-131500", m.group(1));

        assertNotNull(link.request("v", BoardInfo.VERSION_REPLY, 1000));
        BoardInfo b = BoardInfo.fromVersion(link.lastLine());
        assertEquals("livemap", b.fw);
        assertEquals("20261020-131500", b.build);

        assertNotNull(link.request("st", BoardInfo.STATUS_REPLY, 1000));
        b.applyStatus(link.lastLine());
        assertTrue(b.chainsKnown);
        assertEquals(400, b.chainTotal());
        assertTrue(log.contains("> st"));
        assertTrue(log.toString().contains("=== ChristmasMapper livemap ==="));
    }

    @Test
    public void wifiAndChains() throws Exception {
        FakeEsp32 esp = new FakeEsp32().withApp("20261020-131500").powerOn();
        EspLink link = new EspLink(esp);
        String cmd = "wifi ssid=" + b64("Home") + ";pass=" + b64("secret");
        Matcher ok = link.request(cmd, Pattern.compile("WiFi OK: (\\S+)"), 1000);
        assertNotNull(ok);
        assertEquals("10.0.0.77", ok.group(1));

        assertNull(link.request("wifi ssid=" + b64("Home") + ";pass=" + b64("wrong"), Pattern.compile("WiFi OK: (\\S+)"), 300));

        assertNotNull(link.request("scan", BoardInfo.SCAN_REPLY, 1000));
        assertEquals(2, BoardInfo.parseScan(link.lastLine()).size());

        assertNotNull(link.request("cfg 16:400,17:400,18:400,19:400", Pattern.compile("Config saved"), 1000));
        assertNotNull(link.waitFor(EspFlasher.BANNER, 1000));
        assertNotNull(link.waitFor(BoardInfo.CONFIG_REPLY, 1000));
        BoardInfo b = new BoardInfo();
        b.applyConfig(link.lastLine());
        assertEquals(1600, b.chainTotal());
    }

    private static String b64(String s) {
        return Base64.getEncoder().encodeToString(s.getBytes(StandardCharsets.UTF_8));
    }
}
