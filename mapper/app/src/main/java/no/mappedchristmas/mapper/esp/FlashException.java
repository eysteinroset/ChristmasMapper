package no.mappedchristmas.mapper.esp;

/** Why flashing failed; the screen turns the kind into Norwegian text, the detail goes to the log. */
public final class FlashException extends Exception {
    public enum Kind {
        /** The chip never answered the ROM loader's SYNC: not in download mode. */
        NO_BOOTLOADER,
        /** It answered, but it is not a classic ESP32. Detail = what it is. */
        WRONG_CHIP,
        /** Timeouts or errors while talking to the loader (often a too-fast baud rate). */
        LINK,
        /** What is in the flash afterwards is not what was written. */
        VERIFY,
        /** Written fine, but the new firmware did not announce itself after the restart. */
        NO_BOOT,
        /** It booted, but reports another build than the one written. Detail = that build. */
        WRONG_BUILD,
        /** The USB connection is gone. */
        USB,
        CANCELLED,
    }

    public final Kind kind;
    public final String detail;
    /** Worth another go from the start at a lower baud rate. */
    final boolean retry;

    public FlashException(Kind kind, String detail) {
        this(kind, detail, false, null);
    }

    FlashException(Kind kind, String detail, boolean retry, Throwable cause) {
        super(kind + (detail != null && !detail.isEmpty() ? ": " + detail : ""), cause);
        this.kind = kind;
        this.detail = detail != null ? detail : "";
        this.retry = retry;
    }
}
