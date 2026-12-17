package no.mappedchristmas.mapper.esp;

import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.util.Log;

import com.hoho.android.usbserial.driver.CommonUsbSerialPort;
import com.hoho.android.usbserial.driver.UsbSerialDriver;
import com.hoho.android.usbserial.driver.UsbSerialPort;
import com.hoho.android.usbserial.driver.UsbSerialProber;
import com.hoho.android.usbserial.util.SerialInputOutputManager;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * The ESP32's USB-serial bridge (CH340 on the DevKit; CP210x and FTDI work too) as a {@link Port},
 * through usb-serial-for-android. A reader thread (the library's SerialInputOutputManager, with
 * an endless read so no data is lost) fills a {@link ByteQueue}; reads take from it with a timeout.
 * Opening does not reset the board: both modem lines are left released.
 */
public final class EspSerial implements Port {
    private static final String TAG = "EspSerial";
    private static final int WRITE_TIMEOUT_MS = 3000;

    public interface Listener {
        /** The connection broke (cable pulled). On the reader thread. */
        void disconnected(IOException e);
    }

    private final UsbSerialPort port;
    private final UsbDevice device;
    private final UsbDeviceConnection conn;
    private final int chipKind;          // see lineKind(): which "both lines" request the chip takes
    private boolean dtr, rts;            // the lines as we last set them (released at open)
    private final SerialInputOutputManager io;
    private final ByteQueue in = new ByteQueue(1 << 20);
    private final Object writeLock = new Object();
    private volatile int baud;
    private volatile boolean closed;
    private final Listener listener;

    private EspSerial(UsbSerialPort port, UsbDevice device, UsbDeviceConnection conn, int baud, Listener listener) {
        this.port = port;
        this.device = device;
        this.conn = conn;
        this.chipKind = lineKind(device);
        this.baud = baud;
        this.listener = listener;
        io = new SerialInputOutputManager(port, new SerialInputOutputManager.Listener() {
            @Override
            public void onNewData(byte[] data) {
                in.put(data, 0, data.length);
            }

            @Override
            public void onRunError(Exception e) {
                if (closed) return;
                PortClosedException gone = new PortClosedException("USB connection lost: " + e.getMessage(), e);
                in.close(gone);
                Listener l = EspSerial.this.listener;
                if (l != null) l.disconnected(gone);
            }
        });
    }

    // ---- finding the board

    /** The serial adapters the library can drive that are plugged in now (no permission needed to look). */
    public static List<UsbSerialDriver> find(UsbManager usb) {
        return UsbSerialProber.getDefaultProber().findAllDrivers(usb);
    }

    /** "CH340", "CP2102", "FT232R", … for the screen. */
    public static String chipName(UsbDevice d) {
        int v = d.getVendorId(), p = d.getProductId();
        if (v == 0x1A86) return p == 0x7523 ? "CH340" : p == 0x5523 ? "CH341" : p == 0x55D4 ? "CH9102" : "CH34x";
        if (v == 0x10C4) return p == 0xEA60 ? "CP2102" : "CP210x";
        if (v == 0x0403) return p == 0x6001 ? "FT232R" : p == 0x6015 ? "FT231X" : "FTDI";
        if (v == 0x303A) return "ESP32 USB";
        String name = d.getProductName();
        return name != null && !name.isEmpty() ? name : String.format(Locale.ROOT, "USB %04X:%04X", v, p);
    }

    /** Opens the first port of driver at baud (115200 8N1). Needs USB permission for the device. */
    public static EspSerial open(UsbManager usb, UsbSerialDriver driver, int baud, Listener listener) throws IOException {
        UsbDevice device = driver.getDevice();
        UsbDeviceConnection c = usb.openDevice(device);
        if (c == null) throw new IOException("could not open the USB device (no permission?)");
        UsbSerialPort p = driver.getPorts().get(0);
        try {
            p.open(c);
            p.setParameters(baud, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE);
            // RTS first: going from "both asserted" through "RTS only" would reset the chip.
            try {
                p.setRTS(false);
                p.setDTR(false);
            } catch (UnsupportedOperationException ignored) {
                // an adapter without modem lines: no auto-reset, nothing to release
            }
            // One USB transfer per SLIP frame instead of one per 32-byte packet (CH340): 1 KiB
            // blocks at 921600 baud would otherwise be limited by the per-transfer overhead.
            if (p instanceof CommonUsbSerialPort) ((CommonUsbSerialPort) p).setWriteBufferSize(16 * 1024);
        } catch (IOException | RuntimeException e) {
            try {
                p.close();
            } catch (IOException ignored) {
            }
            throw e instanceof IOException ? (IOException) e : new IOException(e.getMessage(), e);
        }
        EspSerial s = new EspSerial(p, device, c, baud, listener);
        s.io.start();
        return s;
    }

    private static final int KIND_OTHER = 0, KIND_CH34X = 1, KIND_CP210X = 2, KIND_FTDI = 3;

    private static int lineKind(UsbDevice d) {
        switch (d.getVendorId()) {
            case 0x1A86: return KIND_CH34X;
            case 0x10C4: return KIND_CP210X;
            case 0x0403: return KIND_FTDI;
            default: return KIND_OTHER;
        }
    }

    /**
     * The chip's own "set modem lines" request with both bits, in one USB transfer (the same
     * requests usb-serial-for-android sends, which carry both lines but are sent per call).
     * Returns false for an adapter it does not know.
     */
    private boolean linesAtOnce(boolean dtr, boolean rts) throws IOException {
        int type, request, value, index;
        switch (chipKind) {
            case KIND_CH34X:   // vendor request 0xA4, inverted bits: DTR = bit 5, RTS = bit 6
                type = 0x40; request = 0xA4; value = ~((dtr ? 0x20 : 0) | (rts ? 0x40 : 0)) & 0xFFFF; index = 0;
                break;
            case KIND_CP210X:  // SET_MHS: DTR = bit 0, RTS = bit 1, with their write masks
                type = 0x41; request = 0x07; value = (dtr ? 1 : 0) | (rts ? 2 : 0) | 0x300; index = 0;
                break;
            case KIND_FTDI:    // SIO_SET_MODEM_CTRL: DTR = bit 0, RTS = bit 1, with their enable masks
                type = 0x40; request = 0x01; value = (dtr ? 1 : 0) | (rts ? 2 : 0) | 0x300; index = 1;
                break;
            default:
                return false;
        }
        int r = conn.controlTransfer(type, request, value, index, null, 0, 1000);
        if (r < 0) throw new IOException("USB modem-line request failed (" + r + ")");
        return true;
    }

    /** Sets the lines, in one transfer when the chip is known; the library keeps its own idea of them in step. */
    private void lines(boolean newDtr, boolean newRts) throws IOException {
        synchronized (writeLock) {
            boolean done = false;
            try {
                done = linesAtOnce(newDtr, newRts);
            } catch (IOException e) {
                Log.w(TAG, "lines at once: " + e.getMessage() + " - falling back to one at a time");
            }
            try {
                if (done) {
                    // Tell the library too, so its next setDTR/setRTS sends the right pair. Each call
                    // re-sends the same state we already set: no change at the chip.
                    if (newDtr != dtr) port.setDTR(newDtr);
                    if (newRts != rts) port.setRTS(newRts);
                } else if (newDtr) {
                    port.setDTR(true);
                    port.setRTS(newRts);
                } else {
                    port.setRTS(newRts);
                    port.setDTR(false);
                }
            } catch (UnsupportedOperationException e) {
                // no modem lines
            }
            dtr = newDtr;
            rts = newRts;
        }
    }

    public UsbDevice device() {
        return device;
    }

    public boolean isClosed() {
        return closed || in.isClosed();
    }

    public void close() {
        if (closed) return;
        closed = true;
        in.close(new PortClosedException("closed"));
        io.stop();
        try {
            port.close();       // also ends the reader thread's blocking read
        } catch (IOException e) {
            Log.w(TAG, "close: " + e.getMessage());
        }
    }

    // ---- Port

    @Override
    public void write(byte[] data, int off, int len) throws IOException {
        if (isClosed()) throw new PortClosedException("USB port closed");
        byte[] b = off == 0 && len == data.length ? data : java.util.Arrays.copyOfRange(data, off, off + len);
        synchronized (writeLock) {
            try {
                port.write(b, WRITE_TIMEOUT_MS);
            } catch (IOException e) {
                // SerialTimeoutException is an InterruptedIOException: not a cancel, a stuck write.
                if (isClosed()) throw new PortClosedException("USB port closed", e);
                throw new IOException("USB write: " + e.getMessage(), e);
            }
        }
    }

    @Override
    public int read(byte[] buf, int off, int len, int timeoutMs) throws IOException {
        return in.read(buf, off, len, timeoutMs);
    }

    @Override
    public void clearInput() {
        in.clear();
    }

    @Override
    public void setBaud(int b) throws IOException {
        if (b == baud) return;
        synchronized (writeLock) {
            port.setParameters(b, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE);
        }
        baud = b;
    }

    @Override
    public int baud() {
        return baud;
    }

    @Override
    public void setDtr(boolean on) throws IOException {
        lines(on, rts);
    }

    @Override
    public void setRts(boolean on) throws IOException {
        lines(dtr, on);
    }

    @Override
    public void setDtrRts(boolean newDtr, boolean newRts) throws IOException {
        lines(newDtr, newRts);
    }
}
