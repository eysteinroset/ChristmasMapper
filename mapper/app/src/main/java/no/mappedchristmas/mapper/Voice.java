package no.mappedchristmas.mapper;

import android.content.Context;
import android.media.AudioAttributes;
import android.media.AudioFocusRequest;
import android.media.AudioManager;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.speech.tts.TextToSpeech;
import android.speech.tts.UtteranceProgressListener;
import android.util.Log;

import java.util.ArrayDeque;
import java.util.Locale;

/**
 * The spoken prompts (live::Phrase), spoken with Android TextToSpeech in English (Locale.US); the text
 * always goes to the listener for the status line. One phrase at a time, in order; Done, NoContact and
 * LostMap interrupt. Each phrase has a cooldown so a chatty engine cannot nag. If no TTS engine or no
 * English voice is available, the phrases are shown as text only.
 * All state lives on the main thread; say() can be called from any thread.
 */
public final class Voice {
    private static final String TAG = "Voice";

    // live::Phrase, same order.
    public static final int NONE = 0, POINT_AT_TREE = 1, CALIBRATING = 2, READY = 3, WALK_LEFT = 4,
            KEEP_GOING = 5, SLOWER = 6, POINT_AT_LIGHTS = 7, HOLD_STILL = 8, CLOSER = 9, FURTHER = 10,
            FILM_TOP = 11, FILM_BOTTOM = 12, TURN_BACK = 13, OTHER_SIDE = 14, STAY_HERE = 15, HALF = 16,
            ALMOST_DONE = 17, DONE = 18, DONE_MISSING = 19, NO_CONTACT = 20, GREAT = 21, LOST_MAP = 22,
            HUNT_HERE = 23, FILM_FROM_BELOW = 24, FILM_FROM_ABOVE = 25, FOUND_SOME = 26, COUNT = 27;

    /** What each phrase says; shown on screen and spoken by TTS. */
    public static final String[] TEXT = {"",
            "Point the camera at the tree and hold it still.",
            "Calibrating.",
            "Ready!",
            "Walk slowly around the tree, to the left.",
            "Keep going.",
            "A little slower.",
            "Point the camera at the lights.",
            "Hold the phone still for a moment.",
            "Move a little closer.",
            "Move a little further away.",
            "Film the top of the tree.",
            "Film the bottom of the tree.",
            "Turn around and walk back.",
            "Walk around to the other side.",
            "Stay here and film slowly up and down.",
            "Halfway there!",
            "Almost done. A few left.",
            "Done! All the lights are mapped.",
            "Done. Some lights were placed approximately.",
            "Can't reach the lights.",
            "Great!",
            "I lost track. Point at the tree again.",
            "Some lights are hiding here. Move closer and film into the tree.",
            "Film up into the tree from below.",
            "Film down into the tree from above.",
            "Found some new ones!"};

    public interface Listener {
        /** Main thread: a phrase starts (TTS or text only). */
        void spoken(int phrase, String text);
    }

    private static final long STALE_MS = 6000;       // advice older than this is dropped unspoken
    private static final long TEXT_ONLY_MS = 1600;   // how long a silent phrase "lasts"
    private static final long TTS_START_MS = 3000;   // give up waiting for the TTS engine after this
    private static final int MAX_QUEUE = 3;

    private static final class Item {
        final int phrase;
        final long t;

        Item(int phrase, long t) {
            this.phrase = phrase;
            this.t = t;
        }
    }

    private final Context ctx;
    private final Listener listener;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final AudioManager audio;
    private final AudioAttributes attrs;
    private final AudioFocusRequest focus;
    private final long[] lastSaid = new long[COUNT];     // uptimeMillis
    private final ArrayDeque<Item> queue = new ArrayDeque<>();
    private TextToSpeech tts;
    private int ttsState;                                // 0 = starting, 1 = ready, -1 = none
    private long ttsStartMs;
    private int token;                                   // identifies the phrase that is playing
    private boolean speaking, focused, released, releaseWhenIdle;
    private final Runnable abandonFocus = this::abandonFocus;
    private final Runnable retryNext = this::next;

    public Voice(Context context, Listener listener) {
        ctx = context.getApplicationContext();
        this.listener = listener;
        audio = (AudioManager) ctx.getSystemService(Context.AUDIO_SERVICE);
        attrs = new AudioAttributes.Builder()
                .setUsage(AudioAttributes.USAGE_ASSISTANCE_NAVIGATION_GUIDANCE)
                .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH)
                .build();
        focus = new AudioFocusRequest.Builder(AudioManager.AUDIOFOCUS_GAIN_TRANSIENT_MAY_DUCK)
                .setAudioAttributes(attrs)
                .build();
        ttsStartMs = SystemClock.uptimeMillis();
        try {
            tts = new TextToSpeech(ctx, status -> main.post(() -> onTtsInit(status)));
        } catch (RuntimeException e) {
            Log.w(TAG, "no TTS engine: text only", e);
            tts = null;
            ttsState = -1;
        }
    }

    /** Queues a phrase (live::Phrase value). Any thread. */
    public void say(int phrase) {
        main.post(() -> enqueue(phrase));
    }

    /** Stops speaking and forgets what is queued (activity paused). */
    public void stop() {
        main.post(() -> {
            queue.clear();
            stopCurrent();
            abandonFocus();
        });
    }

    /** Frees TTS once the queue is empty (so "Done!" is heard to the end). */
    public void releaseWhenIdle() {
        main.post(() -> {
            releaseWhenIdle = true;
            if (!speaking && queue.isEmpty()) release();
        });
    }

    private static boolean urgent(int p) {
        return p == DONE || p == DONE_MISSING || p == NO_CONTACT || p == LOST_MAP;
    }

    private static long cooldownMs(int p) {
        switch (p) {
            case NO_CONTACT: return 15000;
            case LOST_MAP: return 8000;
            case DONE: case DONE_MISSING: case READY: return 3000;
            default: return 5000;
        }
    }

    private void enqueue(int p) {
        if (released || p <= NONE || p >= COUNT) return;
        long now = SystemClock.uptimeMillis();
        if (lastSaid[p] != 0 && now - lastSaid[p] < cooldownMs(p)) return;
        for (Item i : queue) if (i.phrase == p) return;
        lastSaid[p] = now;
        if (urgent(p)) {
            queue.clear();
            stopCurrent();
        } else {
            while (queue.size() >= MAX_QUEUE) queue.pollFirst();   // stale advice is worse than none
        }
        queue.addLast(new Item(p, now));
        next();
    }

    private void next() {
        if (speaking || released) return;
        long now = SystemClock.uptimeMillis();
        Item it;
        while ((it = queue.peekFirst()) != null && !urgent(it.phrase) && now - it.t > STALE_MS) queue.pollFirst();
        if (it == null) {
            main.removeCallbacks(abandonFocus);
            main.postDelayed(abandonFocus, 700);
            if (releaseWhenIdle) release();
            return;
        }
        int p = it.phrase;
        if (ttsState == 0) {
            if (now - ttsStartMs < TTS_START_MS) {       // TTS still starting: wait a little
                main.removeCallbacks(retryNext);
                main.postDelayed(retryNext, 250);
                return;
            }
            Log.i(TAG, "TTS did not start in time: text only");
            ttsState = -1;
        }
        queue.pollFirst();
        listener.spoken(p, TEXT[p]);
        int tok = ++token;
        speaking = true;
        if (ttsState == 1 && speak(TEXT[p], tok)) return;
        main.postDelayed(() -> finished(tok), TEXT_ONLY_MS);   // text only
    }

    private boolean speak(String text, int tok) {
        requestFocus();
        try {
            return tts.speak(text, TextToSpeech.QUEUE_FLUSH, null, "p" + tok) == TextToSpeech.SUCCESS;
        } catch (RuntimeException e) {
            Log.w(TAG, "speak", e);
            return false;
        }
    }

    /** The phrase with this token has ended (late callbacks of interrupted phrases are ignored). */
    private void finished(int tok) {
        if (tok != token || !speaking) return;
        speaking = false;
        next();
    }

    private void stopCurrent() {
        token++;
        if (tts != null && ttsState == 1) tts.stop();
        speaking = false;
    }

    private void onTtsInit(int status) {
        if (released || tts == null) return;
        int r = TextToSpeech.LANG_NOT_SUPPORTED;
        if (status == TextToSpeech.SUCCESS) {
            for (Locale l : new Locale[]{Locale.US, Locale.UK, Locale.ENGLISH}) {
                r = tts.setLanguage(l);
                if (r >= TextToSpeech.LANG_AVAILABLE) break;
            }
        }
        if (r >= TextToSpeech.LANG_AVAILABLE) {
            ttsState = 1;
            tts.setAudioAttributes(attrs);
            tts.setOnUtteranceProgressListener(new UtteranceProgressListener() {
                @Override public void onStart(String id) {}

                @Override public void onDone(String id) {
                    main.post(() -> finished(tokenOf(id)));
                }

                @Override public void onError(String id) {
                    main.post(() -> finished(tokenOf(id)));
                }
            });
        } else {
            Log.i(TAG, "no English TTS (status " + status + ", language " + r + "): text only");
            ttsState = -1;
        }
        next();
    }

    private static int tokenOf(String id) {
        try {
            return Integer.parseInt(id.substring(1));
        } catch (RuntimeException e) {
            return -1;
        }
    }

    private void requestFocus() {
        main.removeCallbacks(abandonFocus);
        if (!focused) focused = audio.requestAudioFocus(focus) == AudioManager.AUDIOFOCUS_REQUEST_GRANTED;
    }

    private void abandonFocus() {
        if (focused) audio.abandonAudioFocusRequest(focus);
        focused = false;
    }

    private void release() {
        if (released) return;
        released = true;
        queue.clear();
        stopCurrent();
        abandonFocus();
        if (tts != null) tts.shutdown();
        tts = null;
    }
}
