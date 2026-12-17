package no.mappedchristmas.mapper;

import android.app.Activity;
import android.content.Intent;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.SeekBar;
import android.widget.Switch;
import android.widget.TextView;

import java.util.Locale;

/**
 * "Xmas FX": the quick effects screen (its own launcher icon). The effects run in the firmware
 * (firmware/livemap/fx.h, on the 3D map); this screen only sends "fx <name> <brightness>",
 * "fxb <brightness>", "txt <text>", "fxc <style>" and "time <epoch>" to the controller over WiFi.
 * "Draw live" opens DrawActivity (paint on the 3D map, streamed to the tree).
 * The firmware itself is flashed over USB with the same guide as the mapper (ControllerActivity).
 */
public final class FxActivity extends Activity {
    // "off" stays last: highlight() leaves that button alone.
    private static final String[] EFFECTS = {"fire", "rainbow", "across", "red", "purple", "snow", "confetti", "clock", "text", "off"};
    private static final int[] BUTTON_IDS = {R.id.fxFire, R.id.fxRainbow, R.id.fxAcross, R.id.fxRed, R.id.fxPurple,
            R.id.fxSnow, R.id.fxConfetti, R.id.fxClock, R.id.fxText, R.id.fxOff};
    private static final int[] MODE_IDS = {R.id.modeSolid, R.id.modeFollow, R.id.modeStatic, R.id.modeDown};
    private static final String PREF_BRIGHTNESS = "fx_brightness", PREF_TEXT = "fx_text", PREF_MODE = "fx_mode",
            PREF_R = "fx_r", PREF_G = "fx_g", PREF_B = "fx_b", PREF_MIRROR = "fx_mirror";
    private static final int MIN_BRIGHTNESS = 8;

    private final Handler main = new Handler(Looper.getMainLooper());
    private final Button[] buttons = new Button[EFFECTS.length];
    private final Button[] modeButtons = new Button[MODE_IDS.length];
    private Settings s;
    private Udp udp;
    private String host = "";
    private boolean lookedForController;
    private TextView hostView, status, brightValue;
    private SeekBar bright, colR, colG, colB;
    private EditText text;
    private Switch mirror;
    private View swatch;
    private Button find;
    private String active = "";
    private int mode;
    private boolean finding;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        setContentView(R.layout.activity_fx);
        hostView = findViewById(R.id.host);
        status = findViewById(R.id.status);
        brightValue = findViewById(R.id.brightValue);
        bright = findViewById(R.id.bright);
        find = findViewById(R.id.find);
        text = findViewById(R.id.text);
        colR = findViewById(R.id.colR);
        colG = findViewById(R.id.colG);
        colB = findViewById(R.id.colB);
        mirror = findViewById(R.id.mirror);
        swatch = findViewById(R.id.swatch);
        for (int i = 0; i < EFFECTS.length; i++) {
            final String name = EFFECTS[i];
            buttons[i] = findViewById(BUTTON_IDS[i]);
            buttons[i].setOnClickListener(v -> start(name));
        }
        for (int i = 0; i < MODE_IDS.length; i++) {
            final int m = i;
            modeButtons[i] = findViewById(MODE_IDS[i]);
            modeButtons[i].setOnClickListener(v -> {
                mode = m;
                showMode();
                sendStyle();
            });
        }
        find.setOnClickListener(v -> findOnNetwork());
        findViewById(R.id.fxDraw).setOnClickListener(v -> startActivity(new Intent(this, DrawActivity.class)));
        findViewById(R.id.controllerSetup).setOnClickListener(
                v -> startActivity(new Intent(this, ControllerActivity.class)));

        SharedPreferences p = prefs();
        bright.setProgress(Math.max(0, Math.min(bright.getMax(), p.getInt(PREF_BRIGHTNESS, 64) - MIN_BRIGHTNESS)));
        brightValue.setText(String.valueOf(brightness()));
        bright.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar sb, int v, boolean fromUser) {
                brightValue.setText(String.valueOf(brightness()));
            }

            @Override public void onStartTrackingTouch(SeekBar sb) {}

            @Override public void onStopTrackingTouch(SeekBar sb) {
                prefs().edit().putInt(PREF_BRIGHTNESS, brightness()).apply();
                send("fxb " + brightness());
            }
        });

        text.setText(p.getString(PREF_TEXT, "MERRY CHRISTMAS"));
        mode = p.getInt(PREF_MODE, 0);
        colR.setProgress(p.getInt(PREF_R, 255));
        colG.setProgress(p.getInt(PREF_G, 60));
        colB.setProgress(p.getInt(PREF_B, 0));
        mirror.setChecked(p.getBoolean(PREF_MIRROR, false));
        showMode();
        showSwatch();
        SeekBar.OnSeekBarChangeListener colour = new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar sb, int v, boolean fromUser) {
                showSwatch();
            }

            @Override public void onStartTrackingTouch(SeekBar sb) {}

            @Override public void onStopTrackingTouch(SeekBar sb) {
                if (mode != 0) {   // a colour slider means: use the colour
                    mode = 0;
                    showMode();
                }
                sendStyle();
            }
        };
        colR.setOnSeekBarChangeListener(colour);
        colG.setOnSeekBarChangeListener(colour);
        colB.setOnSeekBarChangeListener(colour);
        mirror.setOnCheckedChangeListener((b, checked) -> sendStyle());

        int side = Ui.dp(this, 18);
        View content = findViewById(R.id.content);
        content.setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            v.setPadding(side, in[1] + Ui.dp(this, 12), side, in[3] + Ui.dp(this, 24));
            return insets;
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        // The USB guide may have changed the controller's address.
        s = Settings.load(this, null);
        if (!s.host.equals(host)) {
            host = s.host;
            hostView.setText(host);
            if (udp != null) udp.close();
            udp = new Udp(host, listener);
        }
        send("time " + System.currentTimeMillis() / 1000);   // the clock, also after a brownout
        send("fx");                                           // what runs now?
    }

    @Override
    protected void onPause() {
        super.onPause();
        prefs().edit().putString(PREF_TEXT, text.getText().toString()).apply();
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        if (udp != null) udp.close();
    }

    private SharedPreferences prefs() {
        return getSharedPreferences(Settings.PREFS, MODE_PRIVATE);
    }

    private int brightness() {
        return bright.getProgress() + MIN_BRIGHTNESS;
    }

    private void start(String name) {
        if (name.equals("clock")) {
            send("time " + System.currentTimeMillis() / 1000);
        } else if (name.equals("text")) {
            String t = text.getText().toString().trim();
            if (t.isEmpty()) t = "MERRY CHRISTMAS";
            prefs().edit().putString(PREF_TEXT, t).apply();
            send("txt " + t);
        }
        if (name.equals("clock") || name.equals("text")) sendStyle();
        send("fx " + name + " " + brightness());
    }

    private String styleCommand() {
        return String.format(Locale.ROOT, "fxc %d %d %d %d %d", mode, colR.getProgress(), colG.getProgress(),
                colB.getProgress(), mirror.isChecked() ? 1 : 0);
    }

    private void sendStyle() {
        prefs().edit().putInt(PREF_MODE, mode).putInt(PREF_R, colR.getProgress()).putInt(PREF_G, colG.getProgress())
                .putInt(PREF_B, colB.getProgress()).putBoolean(PREF_MIRROR, mirror.isChecked()).apply();
        send(styleCommand());
    }

    private void showMode() {
        for (int i = 0; i < modeButtons.length; i++) Ui.primary(modeButtons[i], i == mode);
    }

    private void showSwatch() {
        swatch.setBackgroundColor(Color.rgb(colR.getProgress(), colG.getProgress(), colB.getProgress()));
    }

    private void send(String cmd) {
        if (udp == null) return;
        status.setText(R.string.fx_sending);
        udp.send(cmd);
    }

    private final Udp.Listener listener = new Udp.Listener() {
        @Override public void done(long tNs, String cmd, String reply) {
            main.post(() -> {
                if (isDestroyed()) return;
                // "fx fire brightness 64, 1200 LEDs"
                if (reply.startsWith("fx ")) {
                    String[] w = reply.split(" ");
                    active = w.length > 1 ? w[1] : "";
                    status.setText(getString(R.string.fx_running, label(active)));
                } else {
                    status.setText(reply);
                }
                highlight();
            });
        }

        @Override public void failed(String cmd, int failuresInARow) {
            main.post(() -> {
                if (isDestroyed()) return;
                status.setText(getString(R.string.fx_no_reply, host));
                if (!lookedForController) {   // an old address? look once
                    lookedForController = true;
                    findOnNetwork();
                }
            });
        }
    };

    private String label(String name) {
        for (int i = 0; i < EFFECTS.length; i++)
            if (EFFECTS[i].equals(name)) return buttons[i].getText().toString().trim();
        return name;
    }

    private void highlight() {
        for (int i = 0; i < EFFECTS.length - 1; i++)   // the off button keeps its red look
            Ui.primary(buttons[i], EFFECTS[i].equals(active));
    }

    private void findOnNetwork() {
        if (finding) return;
        finding = true;
        find.setEnabled(false);
        find.setAlpha(0.4f);
        status.setText(R.string.finding);
        NetFinder.run(this, (f, text) -> {
            finding = false;
            find.setEnabled(true);
            find.setAlpha(1f);
            status.setText(text);
            if (f == null) return;
            s.host = f.ip;
            if (f.fw != null) s.espFw = f.fw;
            if (f.build != null) s.espBuild = f.build;
            s.save(this);
            host = f.ip;
            hostView.setText(host);
            if (udp != null) udp.close();
            udp = new Udp(host, listener);
            send("fx");
        });
    }
}
