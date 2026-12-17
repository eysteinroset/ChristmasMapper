package no.mappedchristmas.mapper.esp;

import java.io.IOException;

/**
 * A serial port as the ESP32 code needs it: bytes both ways, the baud rate, and the two modem
 * lines that the usual auto-reset circuit on ESP32 boards wires to EN (RTS) and GPIO0 (DTR).
 * Plain Java so the protocol code runs (and is tested) on the PC too; on the phone it is
 * {@link EspSerial} (USB), in the tests a simulated ESP32.
 */
public interface Port {
    void write(byte[] data, int off, int len) throws IOException;

    default void write(byte[] data) throws IOException {
        write(data, 0, data.length);
    }

    /**
     * Copies up to len received bytes into buf, waiting up to timeoutMs for the first one
     * (0 = only what is there already). Returns the number of bytes, 0 on timeout.
     */
    int read(byte[] buf, int off, int len, int timeoutMs) throws IOException;

    /** Forgets everything received so far. */
    void clearInput();

    void setBaud(int baud) throws IOException;

    int baud();

    /** DTR asserted (true) pulls GPIO0 low through the auto-reset circuit (unless RTS is asserted too). */
    void setDtr(boolean on) throws IOException;

    /** RTS asserted (true) pulls EN low = the chip is held in reset (unless DTR is asserted too). */
    void setRts(boolean on) throws IOException;

    /**
     * Both lines in one go. Entering the bootloader means going from "EN low, GPIO0 high" (DTR off,
     * RTS on) to "EN high, GPIO0 low" (DTR on, RTS off): with two separate USB transfers the chip
     * leaves reset in between with GPIO0 still high and boots normally, unless the EN capacitor is
     * slow. Adapters that can set both lines in one transfer override this.
     */
    default void setDtrRts(boolean dtr, boolean rts) throws IOException {
        if (dtr) {
            setDtr(true);
            setRts(rts);
        } else {
            setRts(rts);
            setDtr(false);
        }
    }
}
