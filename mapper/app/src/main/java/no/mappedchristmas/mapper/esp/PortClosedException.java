package no.mappedchristmas.mapper.esp;

import java.io.IOException;

/** The port is gone (USB cable pulled, or closed by us): retrying makes no sense. */
public class PortClosedException extends IOException {
    public PortClosedException(String message) {
        super(message);
    }

    public PortClosedException(String message, Throwable cause) {
        super(message, cause);
    }
}
