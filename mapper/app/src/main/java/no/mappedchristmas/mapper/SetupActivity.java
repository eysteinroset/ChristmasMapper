package no.mappedchristmas.mapper;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.content.res.ColorStateList;
import android.graphics.Color;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.util.Log;
import android.view.View;
import android.widget.Button;
import android.widget.EditText;
import android.widget.PopupMenu;
import android.widget.RadioGroup;
import android.widget.SeekBar;
import android.widget.TextView;
import android.widget.Toast;

import no.mappedchristmas.mapper.esp.BoardInfo;
import no.mappedchristmas.mapper.esp.EspSerial;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The first screen: where the controller is (address, "Find" on the network, "Test", and the way
 * into the USB setup guide), which chains hang on which pins, LED spacing and how far the user can
 * walk around the tree, a "light all" tool to inspect the hung lights, and the one big button.
 * Everything is remembered (Settings).
 */
public class SetupActivity extends Activity {
    private static final String TAG = "Setup";
    private static final int REQ_CAMERA = 1;
    private static final Pattern RSSI = Pattern.compile("(-\\d{2,3})\\s*dBm");

    private CodePlan plan;                 // null if the asset could not be read
    private Settings s;
    private final Handler main = new Handler(Looper.getMainLooper());
    private HandlerThread netThread;
    private Handler net;                   // one command at a time to the ESP32
    private volatile String hostName;
    private boolean autoTested, resumedOnce, finding, receiverOn;

    // "Light all": the newest colour wins, one send in flight.
    private final Object colourLock = new Object();
    private String pendingColour;
    private boolean colourBusy;

    private EditText host, spacing;
    private TextView testStatus, testDetail, findStatus, controllerInfo, applyStatus, redValue, greenValue, blueValue;
    private View testDot, swatch, startBar, content, find;
    private SeekBar red, green, blue;
    private Button test, apply, showMap, controllerSetup;
    private ChainEditor editor;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        setContentView(R.layout.activity_setup);
        try {
            plan = CodePlan.load(this);
        } catch (Exception e) {
            Log.e(TAG, "code plan", e);
            Toast.makeText(this, getString(R.string.plan_missing, String.valueOf(e.getMessage())), Toast.LENGTH_LONG).show();
        }
        s = Settings.load(this, plan);
        hostName = s.host;
        netThread = new HandlerThread("setup-net");
        netThread.start();
        net = new Handler(netThread.getLooper());

        host = findViewById(R.id.host);
        spacing = findViewById(R.id.spacing);
        testStatus = findViewById(R.id.testStatus);
        testDetail = findViewById(R.id.testDetail);
        testDot = findViewById(R.id.testDot);
        test = findViewById(R.id.test);
        find = findViewById(R.id.find);
        findStatus = findViewById(R.id.findStatus);
        controllerSetup = findViewById(R.id.controllerSetup);
        controllerInfo = findViewById(R.id.controllerInfo);
        apply = findViewById(R.id.apply);
        applyStatus = findViewById(R.id.applyStatus);
        red = findViewById(R.id.red);
        green = findViewById(R.id.green);
        blue = findViewById(R.id.blue);
        redValue = findViewById(R.id.redValue);
        greenValue = findViewById(R.id.greenValue);
        blueValue = findViewById(R.id.blueValue);
        swatch = findViewById(R.id.swatch);
        showMap = findViewById(R.id.showMap);
        startBar = findViewById(R.id.startBar);
        content = findViewById(R.id.content);

        // Controller
        host.setText(s.host);
        Ui.onTextChanged(host, () -> {
            s.host = host.getText().toString().trim();
            hostName = s.host;
            s.save(this);
        });
        test.setOnClickListener(v -> runTest(true));
        find.setOnClickListener(v -> findOnNetwork());
        controllerSetup.setOnClickListener(v -> startActivity(new Intent(this, ControllerActivity.class)));

        // Chains
        editor = new ChainEditor(this, findViewById(R.id.chainEditor), plan, s, null);
        apply.setOnClickListener(v -> applyChains());

        // Mapping
        spacing.setText(formatCm(s.spacingCm));
        Ui.onTextChanged(spacing, () -> {
            try {
                float cm = Float.parseFloat(spacing.getText().toString().trim().replace(',', '.'));
                if (cm >= 1 && cm <= 200) {
                    s.spacingCm = cm;
                    s.save(this);
                }
            } catch (NumberFormatException ignored) {
            }
        });
        android.widget.Switch curtains = findViewById(R.id.curtains);
        curtains.setChecked(s.curtain);
        curtains.setOnCheckedChangeListener((b, on) -> {
            s.curtain = on;
            s.save(this);
        });
        RadioGroup walk = findViewById(R.id.walk);
        int[] walkIds = {R.id.walkFull, R.id.walkHalf, R.id.walkQuarter};
        walk.check(walkIds[s.walkMode]);
        walk.setOnCheckedChangeListener((g, id) -> {
            for (int i = 0; i < walkIds.length; i++) if (walkIds[i] == id) s.walkMode = i;
            s.save(this);
        });

        // Light all
        for (SeekBar b : new SeekBar[]{red, green, blue}) b.setMax(Settings.MAX_LIGHT);
        red.setProgress(Math.min(s.red, Settings.MAX_LIGHT));
        green.setProgress(Math.min(s.green, Settings.MAX_LIGHT));
        blue.setProgress(Math.min(s.blue, Settings.MAX_LIGHT));
        SeekBar.OnSeekBarChangeListener seek = new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar b, int p, boolean fromUser) {
                readColour();
                if (fromUser) sendColour(s.rgbCommand());
            }

            @Override
            public void onStartTrackingTouch(SeekBar b) {}

            @Override
            public void onStopTrackingTouch(SeekBar b) {
                s.save(SetupActivity.this);
                sendColour(s.rgbCommand());
            }
        };
        red.setOnSeekBarChangeListener(seek);
        green.setOnSeekBarChangeListener(seek);
        blue.setOnSeekBarChangeListener(seek);
        readColour();
        findViewById(R.id.lightOff).setOnClickListener(v -> sendColour("0"));

        showMap.setOnClickListener(v -> startActivity(new Intent(this, ViewerActivity.class)));
        findViewById(R.id.start).setOnClickListener(v -> startMapping());
        View settingsButton = findViewById(R.id.settings);
        settingsButton.setOnClickListener(v -> showMenu(settingsButton));

        // Edge to edge: pad for the bars; with the keyboard up, hide the start button and make room.
        View root = findViewById(R.id.root);
        int side = Ui.dp(this, 18);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            boolean ime = in[4] > 0;
            root.setPadding(in[0], 0, in[2], ime ? in[4] : 0);
            startBar.setVisibility(ime ? View.GONE : View.VISIBLE);
            startBar.setPadding(side, Ui.dp(this, 22), side, in[3] + Ui.dp(this, 16));
            content.setPadding(side, in[1] + Ui.dp(this, 12), side,
                    ime ? Ui.dp(this, 24) : in[3] + Ui.dp(this, 112));
            return insets;
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (resumedOnce) reloadSettings();   // the controller guide may have changed address and chains
        resumedOnce = true;
        showMap.setVisibility(LedMap.file(this).exists() ? View.VISIBLE : View.GONE);
        IntentFilter plug = new IntentFilter(UsbManager.ACTION_USB_DEVICE_ATTACHED);
        plug.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= 33) registerReceiver(usbReceiver, plug, Context.RECEIVER_EXPORTED);
        else registerReceiver(usbReceiver, plug);
        receiverOn = true;
        showController();
        if (!autoTested) {   // a quick contact check when the app opens
            autoTested = true;
            runTest(true);
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        if (receiverOn) {
            unregisterReceiver(usbReceiver);
            receiverOn = false;
        }
        s.save(this);
    }

    /** Picks up what another screen saved (the guide sets the address and the chains). */
    private void reloadSettings() {
        Settings fresh = Settings.load(this, plan);
        boolean hostChanged = !fresh.host.equals(s.host);
        // Keep what only this screen edits; take the rest.
        fresh.spacingCm = s.spacingCm;
        fresh.walkMode = s.walkMode;
        fresh.red = s.red;
        fresh.green = s.green;
        fresh.blue = s.blue;
        s = fresh;
        hostName = s.host;
        if (hostChanged) {
            host.setText(s.host);
            runTest(true);
        }
        editor.setSettings(s);
    }

    /** USB plugged in or out while this screen is showing: the setup button says so. */
    private final BroadcastReceiver usbReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context c, Intent i) {
            showController();
        }
    };

    /** The controller card's way into the guide: highlighted when a board is on the cable. */
    private void showController() {
        UsbManager usb = (UsbManager) getSystemService(USB_SERVICE);
        boolean onUsb = usb != null && !EspSerial.find(usb).isEmpty();
        controllerSetup.setText(onUsb ? R.string.controller_setup_attached : R.string.controller_setup);
        Ui.primary(controllerSetup, onUsb);
        controllerSetup.setCompoundDrawableTintList(onUsb ? ColorStateList.valueOf(getColor(R.color.text_on_accent)) : null);
        controllerInfo.setText(s.espFw != null && !s.espFw.isEmpty()
                ? getString(R.string.controller_last_seen, (s.espFw + " " + s.espBuild).trim())
                : getString(R.string.controller_never));
    }

    private void findOnNetwork() {
        if (finding) return;
        finding = true;
        find.setEnabled(false);
        find.setAlpha(0.4f);
        findStatus.setText(R.string.finding);
        findStatus.setVisibility(View.VISIBLE);
        NetFinder.run(this, (f, text) -> {
            finding = false;
            find.setEnabled(true);
            find.setAlpha(1f);
            findStatus.setText(text);
            if (f == null) return;
            if (f.fw != null) s.espFw = f.fw;
            if (f.build != null) s.espBuild = f.build;
            host.setText(f.ip);              // saves, via the watcher
            showController();
            runTest(false);
        });
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        netThread.quitSafely();
    }

    // ---- controller

    /**
     * Asks the controller who it is and what hangs on it. No answer and mayFind: the address is
     * probably an old one (the router hands out a new one now and then), so look for the controller.
     */
    private void runTest(boolean mayFind) {
        String h = hostName;
        if (h.isEmpty()) {
            if (mayFind) findOnNetwork();
            return;
        }
        test.setEnabled(false);
        testStatus.setText(R.string.testing);
        setDot(R.color.text_dim);
        net.post(() -> {
            String v = Udp.sendSync(h, "v", Udp.TRIES);
            String i = v != null ? Udp.sendSync(h, "i", Udp.TRIES) : null;
            String cfg = v != null ? Udp.sendSync(h, "cfg", Udp.TRIES) : null;
            main.post(() -> {
                if (isDestroyed()) return;
                test.setEnabled(true);
                if (v == null) {
                    setDot(R.color.red);
                    testStatus.setText(getString(R.string.test_fail, h));
                    testDetail.setVisibility(View.GONE);
                    if (mayFind) findOnNetwork();
                    return;
                }
                setDot(R.color.green_bright);
                BoardInfo b = BoardInfo.fromVersion(v);
                if (b != null) {          // remember which firmware answered (the card's "Last seen")
                    s.espFw = b.fw;
                    s.espBuild = b.build != null ? b.build : "";
                    s.save(this);
                    showController();
                }
                Matcher m = i != null ? RSSI.matcher(i) : null;
                testStatus.setText(m != null && m.find()
                        ? getString(R.string.test_ok_rssi, m.group(1).replace('-', '−'))
                        : getString(R.string.test_ok));
                testDetail.setText(i != null ? getString(R.string.test_built_info, v, i) : getString(R.string.test_built, v));
                testDetail.setVisibility(View.VISIBLE);
                if (cfg != null) adoptChains(cfg);
            });
        });
    }

    /**
     * The controller knows what hangs on which pin (set in the USB guide or with "Send to the
     * controller"), so its list replaces the one remembered here.
     */
    private void adoptChains(String cfg) {
        BoardInfo b = new BoardInfo();
        b.applyConfig(cfg);
        if (!b.chainsKnown || b.pins.length == 0) return;
        String board = b.board != null ? b.board : "";
        boolean changed = !b.sameChains(s.pins, s.counts) || !board.equals(s.board);
        s.pins = b.pins.clone();
        s.counts = b.counts.clone();
        s.board = board;
        s.save(this);
        editor.setUsablePins(b.usablePins);
        if (!changed) return;
        editor.setSettings(s);
        applyStatus.setVisibility(View.VISIBLE);
        applyStatus.setTextColor(getColor(R.color.text_muted));
        applyStatus.setText(getString(R.string.chains_from_controller, s.pins.length, s.total()));
    }

    private void setDot(int colour) {
        testDot.setBackgroundTintList(ColorStateList.valueOf(getColor(colour)));
    }

    // ---- chains (the list itself is ChainEditor)

    private void applyChains() {
        String h = hostName, cmd = "cfg " + s.chainsText();
        apply.setEnabled(false);
        applyStatus.setVisibility(View.VISIBLE);
        applyStatus.setTextColor(getColor(R.color.text_muted));
        applyStatus.setText(R.string.applying);
        net.post(() -> {
            String r = Udp.sendSync(h, cmd, Udp.TRIES);
            main.post(() -> {
                if (isDestroyed()) return;
                apply.setEnabled(true);
                boolean ok = r != null && !r.toLowerCase(Locale.ROOT).contains("err");
                applyStatus.setTextColor(getColor(ok ? R.color.green_bright : R.color.red_text));
                applyStatus.setText(r != null ? getString(R.string.apply_ok, r) : getString(R.string.apply_fail));
            });
        });
    }

    // ---- light all

    private void readColour() {
        s.red = red.getProgress();
        s.green = green.getProgress();
        s.blue = blue.getProgress();
        redValue.setText(String.valueOf(s.red));
        greenValue.setText(String.valueOf(s.green));
        blueValue.setText(String.valueOf(s.blue));
        // The swatch shows the hue at full brightness (the LEDs themselves are far brighter than a screen).
        int max = Math.max(s.red, Math.max(s.green, s.blue));
        int c = max == 0 ? Color.BLACK
                : Color.rgb(255 * s.red / max, 255 * s.green / max, 255 * s.blue / max);
        swatch.setBackgroundTintList(ColorStateList.valueOf(c));
    }

    /** Sends a colour command; while one is under way only the newest waiting one is kept. */
    private void sendColour(String cmd) {
        synchronized (colourLock) {
            pendingColour = cmd;
            if (colourBusy) return;
            colourBusy = true;
        }
        net.post(colourSender);
    }

    private final Runnable colourSender = () -> {
        while (true) {
            String cmd;
            synchronized (colourLock) {
                cmd = pendingColour;
                pendingColour = null;
                if (cmd == null) {
                    colourBusy = false;
                    return;
                }
            }
            String r = Udp.sendSync(hostName, cmd, 2);
            if (r == null) main.post(() -> Toast.makeText(this, R.string.light_no_reply, Toast.LENGTH_SHORT).show());
            try {
                Thread.sleep(60);   // ~10 updates a second while dragging is plenty
            } catch (InterruptedException e) {
                return;
            }
        }
    };

    // ---- start, map, archive

    private void startMapping() {
        s.save(this);
        if (s.host.isEmpty()) {
            Toast.makeText(this, R.string.need_host, Toast.LENGTH_SHORT).show();
            host.requestFocus();
            return;
        }
        if (s.total() == 0) {
            Toast.makeText(this, R.string.need_leds, Toast.LENGTH_SHORT).show();
            return;
        }
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return;
        }
        startActivity(new Intent(this, MapActivity.class));
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        super.onRequestPermissionsResult(code, perms, results);
        if (code != REQ_CAMERA) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED)
            startActivity(new Intent(this, MapActivity.class));
        else
            Toast.makeText(this, R.string.camera_permission, Toast.LENGTH_LONG).show();
    }

    private void showMenu(View anchor) {
        PopupMenu menu = new PopupMenu(this, anchor);
        menu.getMenu().add(R.string.new_map);
        menu.setOnMenuItemClickListener(item -> {
            new AlertDialog.Builder(this)
                    .setTitle(R.string.new_map_title)
                    .setMessage(R.string.new_map_message)
                    .setNegativeButton(R.string.cancel, null)
                    .setPositiveButton(R.string.new_map_confirm, (d, w) -> archive())
                    .show();
            return true;
        });
        menu.show();
    }

    /** "New map": moves the recordings and the map into old-<time>/ (nothing is deleted). */
    private void archive() {
        File dir = LedMap.file(this).getParentFile();
        File[] files = dir != null ? dir.listFiles((d, n) -> n.endsWith(".rec") || n.equals(LedMap.FILE)) : null;
        if (files == null || files.length == 0) {
            Toast.makeText(this, R.string.archive_empty, Toast.LENGTH_SHORT).show();
            return;
        }
        File old = new File(dir, "old-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()));
        int n = 0;
        if (old.isDirectory() || old.mkdirs())
            for (File f : files) if (f.renameTo(new File(old, f.getName()))) n++;
        Toast.makeText(this, getResources().getQuantityString(R.plurals.archived, n, n, old.getName()),
                Toast.LENGTH_LONG).show();
        showMap.setVisibility(LedMap.file(this).exists() ? View.VISIBLE : View.GONE);
    }

    // ---- helpers

    private static String formatCm(float cm) {
        return cm == Math.round(cm) ? String.valueOf(Math.round(cm)) : String.format(Locale.ROOT, "%.1f", cm);
    }
}
