package no.mappedchristmas.mapper.esp;

import java.io.IOException;

/**
 * A bounded FIFO of bytes between a producer thread (the USB reader) and one consumer that reads
 * with a timeout. When it is full the oldest bytes are dropped (the consumer is far behind and
 * that data is stale anyway). Once closed, reads fail with the given reason after the bytes that
 * are still queued have been taken.
 */
public final class ByteQueue {
    private final byte[] ring;
    private int head, size;          // guarded by this
    private IOException closed;      // guarded by this
    private long dropped;            // guarded by this

    public ByteQueue(int capacity) {
        ring = new byte[capacity];
    }

    public synchronized void put(byte[] data, int off, int len) {
        if (closed != null) return;
        for (int i = 0; i < len; i++) {
            if (size == ring.length) {        // full: drop the oldest byte
                head = (head + 1) % ring.length;
                size--;
                dropped++;
            }
            ring[(head + size) % ring.length] = data[off + i];
            size++;
        }
        notifyAll();
    }

    /** Waits up to timeoutMs for at least one byte; returns how many were copied (0 = timeout). */
    public synchronized int read(byte[] buf, int off, int len, int timeoutMs) throws IOException {
        if (len <= 0) return 0;
        long deadline = System.nanoTime() + Math.max(0, timeoutMs) * 1_000_000L;
        while (size == 0) {
            if (closed != null) throw closed;
            long left = deadline - System.nanoTime();
            if (left <= 0) return 0;
            try {
                wait(Math.max(1, left / 1_000_000L));
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new java.io.InterruptedIOException("interrupted");
            }
        }
        int n = Math.min(len, size);
        for (int i = 0; i < n; i++) buf[off + i] = ring[(head + i) % ring.length];
        head = (head + n) % ring.length;
        size -= n;
        return n;
    }

    public synchronized int available() {
        return size;
    }

    public synchronized void clear() {
        head = 0;
        size = 0;
    }

    /** No more data will come; readers get {@code reason} once the queue is empty. */
    public synchronized void close(IOException reason) {
        if (closed == null) closed = reason;
        notifyAll();
    }

    public synchronized boolean isClosed() {
        return closed != null;
    }

    public synchronized long dropped() {
        return dropped;
    }
}
