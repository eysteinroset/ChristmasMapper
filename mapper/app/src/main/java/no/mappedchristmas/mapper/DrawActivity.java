package no.mappedchristmas.mapper;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.SharedPreferences;
import android.content.res.ColorStateList;
import android.graphics.Color;
import android.graphics.drawable.GradientDrawable;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.SeekBar;
import android.widget.Switch;
import android.widget.TextView;
import android.widget.Toast;

import java.util.ArrayList;
import java.util.List;

/**
 * "Draw live" (from Xmas FX): paint on the 3D map and see it on the tree right away.
 * Sends "draw <brightness>" once (text, UDP 4210), then streams the canvas (DrawSender, UDP 4212).
 * Leaving the screen leaves the drawing on the tree, and the canvas is kept (DrawStore autosave) and
 * comes back the next time. The diskette saves, opens and deletes named drawings, and plays several
 * of them as a flip book (the controller keeps and plays the pages itself).
 *
 * "Living paint": the row of paints picks how the paint behaves (glitter, pulse, rainbow, fire, snow,
 * magic stroke); the controller animates it (firmware/livemap/paint.h), the phone only sends the canvas.
 */
public final class DrawActivity extends Activity {
    private static final String PREF_HUE = "draw_hue", PREF_SIZE = "draw_size", PREF_HIDE = "draw_hide", PREF_NAME = "draw_name", PREF_PAINT = "draw_paint",
            PREF_BOOK = "draw_book";   // "sec\nname\nname…" while a book plays
    // The paints, in the order of the buttons.
    private static final int[] PAINTS = {PaintNative.SOLID, PaintNative.GLITTER, PaintNative.PULSE, PaintNative.RAINBOW,
            PaintNative.FIRE, PaintNative.SNOW, PaintNative.RUNNER, DrawView.ERASER};
    private static final int[] PAINT_LABEL = {R.string.paint_solid, R.string.paint_glitter, R.string.paint_pulse,
            R.string.paint_rainbow, R.string.paint_fire, R.string.paint_snow, R.string.paint_runner, R.string.paint_eraser};
    private static final int[] PAINT_HINT = {R.string.draw_hint, R.string.paint_glitter_hint, R.string.paint_pulse_hint,
            R.string.paint_rainbow_hint, R.string.paint_fire_hint, R.string.paint_snow_hint, R.string.paint_runner_hint,
            R.string.paint_eraser_hint};
    private static final float MIN_R = 0.03f;     // metres: about one LED

    private final Handler main = new Handler(Looper.getMainLooper());
    private DrawView view;
    private SeekBar hue, size;
    private View sizeDot;
    private TextView status;
    private Udp udp;
    private DrawSender sender;
    private String host;
    private int leds;
    private int paint;                 // index into PAINTS
    private Button[] paintButtons = new Button[0];
    private boolean bookPlaying, resumed;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        setContentView(R.layout.activity_draw);
        view = findViewById(R.id.draw);
        hue = findViewById(R.id.hue);
        size = findViewById(R.id.size);
        sizeDot = findViewById(R.id.sizeDot);
        status = findViewById(R.id.status);
        Switch hide = findViewById(R.id.hideBack);
        View top = findViewById(R.id.top), bottom = findViewById(R.id.bottom);
        int pad = Ui.dp(this, 18);
        findViewById(R.id.root).setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            top.setPadding(in[0] + pad, in[1] + Ui.dp(this, 8), in[2] + pad, 0);
            bottom.setPadding(in[0] + pad, 0, in[2] + pad, in[3] + Ui.dp(this, 12));
            return insets;
        });
        View.OnLayoutChangeListener fit = (v, l, t, r, b, ol, ot, or, ob) ->
                view.setFreeArea(top.getBottom(), view.getHeight() - bottom.getTop());
        top.addOnLayoutChangeListener(fit);
        bottom.addOnLayoutChangeListener(fit);
        findViewById(R.id.back).setOnClickListener(v -> finish());
        findViewById(R.id.disk).setOnClickListener(v -> diskMenu());

        LedMap map;
        try {
            map = LedMap.load(LedMap.file(this));
        } catch (Exception e) {
            status.setText(getString(R.string.viewer_no_map) + ": " + e.getMessage());
            return;
        }
        leds = map.total;
        for (int id : map.ids) leds = Math.max(leds, id);
        view.setMap(map, new DrawView.Canvas() {
            @Override public void changed(int id, int rgb, int meta) {
                if (sender != null) sender.set(id, rgb, meta);
            }

            @Override public void bookTouched() {
                stopBook();
            }
        });

        // The paints: one button each, the chosen one is lit.
        LinearLayout row = findViewById(R.id.paints);
        paintButtons = new Button[PAINTS.length];
        paint = Math.max(0, Math.min(PAINTS.length - 1, prefs().getInt(PREF_PAINT, 0)));
        for (int i = 0; i < PAINTS.length; i++) {
            Button b = new Button(this, null, 0, R.style.Widget_Mapper_Button_Secondary);
            b.setText(PAINT_LABEL[i]);
            b.setAllCaps(false);
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT,
                    LinearLayout.LayoutParams.WRAP_CONTENT);
            lp.setMarginEnd(Ui.dp(this, 8));
            row.addView(b, lp);
            final int k = i;
            b.setOnClickListener(v -> {
                paint = k;
                prefs().edit().putInt(PREF_PAINT, k).apply();
                status.setText(PAINT_HINT[k]);
                updateBrush();
            });
            paintButtons[i] = b;
        }

        // The rainbow slider: hue across, white at the far right end.
        int[] stops = new int[25];
        for (int i = 0; i < stops.length; i++) stops[i] = 0xFF000000 | colourAt(i * 1000 / (stops.length - 1));
        GradientDrawable rainbow = new GradientDrawable(GradientDrawable.Orientation.LEFT_RIGHT, stops);
        rainbow.setCornerRadius(Ui.dp(this, 10));
        hue.setBackground(rainbow);

        SharedPreferences p = prefs();
        hue.setProgress(p.getInt(PREF_HUE, 0));
        size.setProgress(p.getInt(PREF_SIZE, 300));
        hide.setChecked(p.getBoolean(PREF_HIDE, false));
        view.setHideBack(hide.isChecked());
        hide.setOnCheckedChangeListener((b, on) -> {
            view.setHideBack(on);
            prefs().edit().putBoolean(PREF_HIDE, on).apply();
        });
        SeekBar.OnSeekBarChangeListener l = new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar sb, int v, boolean fromUser) {
                updateBrush();
            }

            @Override public void onStartTrackingTouch(SeekBar sb) {}

            @Override public void onStopTrackingTouch(SeekBar sb) {
                prefs().edit().putInt(PREF_HUE, hue.getProgress()).putInt(PREF_SIZE, size.getProgress()).apply();
            }
        };
        hue.setOnSeekBarChangeListener(l);
        size.setOnSeekBarChangeListener(l);
        updateBrush();

        findViewById(R.id.clear).setOnClickListener(v -> {
            if (bookPlaying) stopBook();
            view.clearAll();
            if (sender != null) sender.clear();
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        view.onResume();
        if (leds <= 0) return;
        resumed = true;
        host = Settings.load(this, null).host;
        udp = new Udp(host, listener);
        view.clearAll();
        try {
            int[][] last = DrawStore.load(this, DrawStore.AUTO);
            if (last != null) view.restore(last[0], last[1]);
        } catch (Exception ignored) {
        }
        // A book that was started from here keeps playing on the tree: show it, and leave the tree alone.
        String[] bk = prefs().getString(PREF_BOOK, "").split("\n");
        if (bk.length >= 2) {
            try {
                List<int[][]> pages = new ArrayList<>();
                for (int i = 1; i < bk.length; i++) {
                    int[][] pg = DrawStore.load(this, bk[i]);
                    if (pg != null) pages.add(pg);
                }
                if (!pages.isEmpty()) {
                    showBook(pages, Integer.parseInt(bk[0]));
                    return;
                }
            } catch (Exception ignored) {
            }
        }
        startLive();
    }

    /** The canvas goes to the tree (again): "draw", then the sender streams everything. */
    private void startLive() {
        bookPlaying = false;
        view.setBook(null, 0);
        if (udp != null) udp.send("draw " + prefs().getInt("fx_brightness", 64));
        if (sender != null) sender.close();
        sender = new DrawSender(host, leds);   // starts black, like the tree after "draw"
        int[][] now = view.snapshot(leds);
        view.restore(now[0], now[1]);          // every LED to the new sender
    }

    private void showBook(List<int[][]> pages, int sec) {
        bookPlaying = true;
        view.setBook(pages, sec);
        status.setText(R.string.book_playing);
    }

    /** Back from the book to the canvas. */
    private void stopBook() {
        if (!bookPlaying) return;
        prefs().edit().remove(PREF_BOOK).apply();
        if (resumed) startLive();
        status.setText(PAINT_HINT[paint]);
    }

    @Override
    protected void onPause() {
        super.onPause();
        view.onPause();
        resumed = false;
        if (leds > 0) {
            try {
                DrawStore.save(this, DrawStore.AUTO, view.snapshot(leds));
            } catch (Exception ignored) {
            }
        }
        if (sender != null) sender.close();
        sender = null;
        if (udp != null) udp.close();
        udp = null;
    }

    // ---- the diskette: save / open / delete

    private void diskMenu() {
        if (leds <= 0) return;
        String[] items = {getString(R.string.draw_new), getString(R.string.draw_save), getString(R.string.draw_open),
                getString(R.string.draw_delete), getString(R.string.book_menu)};
        new AlertDialog.Builder(this).setTitle(R.string.draw_disk_title).setItems(items, (d, which) -> {
            if (which == 4) {
                bookDialog();
            } else if (which == 0) {   // new: an empty canvas without a name (saved drawings are untouched)
                if (bookPlaying) stopBook();
                view.clearAll();
                if (sender != null) sender.clear();
                prefs().edit().remove(PREF_NAME).apply();
            } else if (which == 1) saveDialog();
            else pick(which == 2);
        }).show();
    }

    private void saveDialog() {
        EditText name = new EditText(this);
        name.setSingleLine(true);
        name.setHint(R.string.draw_name_hint);
        name.setText(prefs().getString(PREF_NAME, ""));
        name.selectAll();
        int pad = Ui.dp(this, 20);
        android.widget.FrameLayout box = new android.widget.FrameLayout(this);
        box.setPadding(pad, Ui.dp(this, 8), pad, 0);
        box.addView(name);
        new AlertDialog.Builder(this).setTitle(R.string.draw_save).setView(box)
                .setNegativeButton(R.string.cancel, null)
                .setPositiveButton(R.string.draw_save_ok, (d, w) -> {
                    String n = name.getText().toString().trim();
                    if (n.isEmpty() || n.equals(DrawStore.AUTO)) return;
                    try {
                        DrawStore.save(this, n, view.snapshot(leds));
                        prefs().edit().putString(PREF_NAME, n).apply();
                        toast(getString(R.string.draw_saved, n));
                    } catch (Exception e) {
                        toast(String.valueOf(e.getMessage()));
                    }
                }).show();
    }

    /** The list of saved drawings: tap one to open it (or to delete it). */
    private void pick(boolean open) {
        List<String> names = DrawStore.list(this);
        if (names.isEmpty()) {
            toast(getString(R.string.draw_none));
            return;
        }
        new AlertDialog.Builder(this).setTitle(open ? R.string.draw_open : R.string.draw_delete)
                .setItems(names.toArray(new String[0]), (d, which) -> {
                    String n = names.get(which);
                    if (!open) {
                        new AlertDialog.Builder(this).setMessage(getString(R.string.draw_delete_ask, n))
                                .setNegativeButton(R.string.cancel, null)
                                .setPositiveButton(R.string.draw_delete, (d2, w2) -> DrawStore.delete(this, n)).show();
                        return;
                    }
                    try {
                        int[][] c = DrawStore.load(this, n);
                        if (c == null) return;
                        if (bookPlaying) stopBook();
                        view.restore(c[0], c[1]);
                        prefs().edit().putString(PREF_NAME, n).apply();
                        toast(getString(R.string.draw_opened, n));
                    } catch (Exception e) {
                        toast(String.valueOf(e.getMessage()));
                    }
                }).setNegativeButton(R.string.cancel, null).show();
    }

    // ---- the flip book: saved drawings one after the other, played by the controller

    private void bookDialog() {
        List<String> names = DrawStore.list(this);
        if (names.isEmpty()) {
            toast(getString(R.string.draw_none));
            return;
        }
        boolean[] on = new boolean[names.size()];
        new AlertDialog.Builder(this).setTitle(R.string.book_pick)
                .setMultiChoiceItems(names.toArray(new String[0]), on, (d, which, checked) -> on[which] = checked)
                .setNegativeButton(R.string.cancel, null)
                .setPositiveButton(R.string.book_next, (d, w) -> {
                    List<String> picked = new ArrayList<>();
                    for (int i = 0; i < on.length && picked.size() < 6; i++) if (on[i]) picked.add(names.get(i));
                    if (picked.isEmpty()) return;
                    int[] secs = {3, 6, 15, 60};
                    String[] speeds = {getString(R.string.book_fast), getString(R.string.book_normal),
                            getString(R.string.book_slow), getString(R.string.book_very_slow)};
                    new AlertDialog.Builder(this).setTitle(R.string.book_speed)
                            .setItems(speeds, (d2, s) -> startBook(picked, secs[s])).show();
                }).show();
    }

    private void startBook(List<String> names, int sec) {
        List<int[][]> pages = new ArrayList<>();
        StringBuilder pref = new StringBuilder().append(sec);
        try {
            for (String n : names) {
                int[][] pg = DrawStore.load(this, n);
                if (pg == null) continue;
                pages.add(pg);
                pref.append('\n').append(n);
            }
        } catch (Exception e) {
            toast(String.valueOf(e.getMessage()));
            return;
        }
        if (pages.isEmpty()) return;
        if (sender != null) sender.close();   // its packets would bring the tree back to the canvas
        sender = null;
        status.setText(R.string.book_sending);
        final String h = host;
        final int n = leds;
        new Thread(() -> {
            try {
                Thread.sleep(150);   // the sender's last packet is out
            } catch (InterruptedException ignored) {
            }
            String err = DrawSender.playBook(h, n, pages, sec);
            main.post(() -> {
                if (isDestroyed()) return;
                if (err != null) {
                    toast(getString(R.string.book_failed, err));
                    if (resumed) startLive();
                    status.setText(PAINT_HINT[paint]);
                    return;
                }
                prefs().edit().putString(PREF_BOOK, pref.toString()).apply();
                showBook(pages, sec);
            });
        }, "book").start();
    }

    private void toast(String s) {
        Toast.makeText(this, s, Toast.LENGTH_SHORT).show();
    }

    private SharedPreferences prefs() {
        return getSharedPreferences(Settings.PREFS, MODE_PRIVATE);
    }

    /** 0..960: the rainbow, 960..1000: white. */
    private static int colourAt(int v) {
        if (v >= 960) return 0xFFFFFF;
        return Color.HSVToColor(new float[]{360f * v / 960f, 1f, 1f}) & 0xFFFFFF;
    }

    private void updateBrush() {
        int rgb = colourAt(hue.getProgress());
        float maxR = Math.max(MIN_R * 2, view.treeRadius() / 2);   // biggest: half the tree's widest width across
        float t = size.getProgress() / 1000f;
        float r = (float) (MIN_R * Math.pow(maxR / MIN_R, t));
        int type = PAINTS[paint];
        view.setBrush(rgb, r, type);
        for (int i = 0; i < paintButtons.length; i++) {
            paintButtons[i].setAlpha(i == paint ? 1f : 0.5f);
            paintButtons[i].setSelected(i == paint);
        }
        ColorStateList tint = ColorStateList.valueOf(0xFF000000 | rgb);
        hue.setThumbTintList(tint);
        size.setThumbTintList(tint);
        sizeDot.setBackgroundTintList(tint);
        float s = 0.35f + 0.65f * t;
        sizeDot.setScaleX(s);
        sizeDot.setScaleY(s);
    }

    private final Udp.Listener listener = new Udp.Listener() {
        @Override public void done(long tNs, String cmd, String reply) {
            main.post(() -> {
                if (!isDestroyed() && reply.startsWith("draw") && !bookPlaying && paint == 0) {
                    status.setText(getString(R.string.draw_ready, leds));
                }
            });
        }

        @Override public void failed(String cmd, int failuresInARow) {
            main.post(() -> {
                if (!isDestroyed()) status.setText(getString(R.string.draw_no_reply, host));
            });
        }
    };
}
