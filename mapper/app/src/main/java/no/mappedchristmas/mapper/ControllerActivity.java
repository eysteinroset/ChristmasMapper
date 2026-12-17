package no.mappedchristmas.mapper;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.app.AlertDialog;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.content.res.ColorStateList;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;
import android.net.wifi.WifiInfo;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.text.InputType;
import android.util.Log;
import android.view.LayoutInflater;
import android.view.Menu;
import android.view.View;
import android.view.WindowManager;
import android.view.inputmethod.InputMethodManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.PopupMenu;
import android.widget.ProgressBar;
import android.widget.RadioGroup;
import android.widget.ScrollView;
import android.widget.TextView;
import android.window.OnBackInvokedDispatcher;

import com.hoho.android.usbserial.driver.UsbSerialDriver;

import no.mappedchristmas.mapper.esp.BoardInfo;
import no.mappedchristmas.mapper.esp.EspFlasher;
import no.mappedchristmas.mapper.esp.EspLink;
import no.mappedchristmas.mapper.esp.EspSerial;
import no.mappedchristmas.mapper.esp.FirmwareBundle;
import no.mappedchristmas.mapper.esp.FlashException;
import no.mappedchristmas.mapper.esp.PortClosedException;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Base64;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The controller guide: set the ESP32 up over the USB cable, one step at a time.
 * <ol>
 * <li>Connect – find the USB-serial bridge, ask for permission, open it, ask "v" / "st".</li>
 * <li>Firmware – the app's bundle against the board's build; install it ({@link EspFlasher}).</li>
 * <li>WiFi – network name (the controller can scan, which shows the signal where it matters) and
 *     password → "wifi …"; the IP it gets becomes the address in the setup.</li>
 * <li>Chains – the chain editor, a wiring picture, "cfg …" (the board restarts).</li>
 * <li>Done.</li>
 * </ol>
 * Opened from the setup screen, or by Android when an ESP32 is plugged in. Every serial job runs
 * on one worker thread; between jobs a pump reads what the board prints (the log, and a restart
 * by its EN button is noticed and the board is read again).
 */
public class ControllerActivity extends Activity {
    private static final String TAG = "Controller";
    private static final String ACTION_USB_PERMISSION = "no.mappedchristmas.mapper.USB_PERMISSION";
    private static final int REQ_LOCATION = 7;
    private static final int LOG_LINES = 400;
    private static final String LIVEMAP = "livemap";
    /** The join result: "WiFi OK: <ip>  ->  <host>.local" or "WiFi FAIL: <reason> ("<ssid>")". */
    private static final Pattern WIFI_RESULT = Pattern.compile("WiFi OK: (\\S+)|WiFi FAIL: ([^(]*)");
    private static final Pattern WIFI_REPLY = Pattern.compile("WiFi: connecting|WiFi OK: (\\S+)|WiFi FAIL: ([^(]*)|wifi: ssid missing");
    private static final Pattern CONFIG_SAVED = Pattern.compile("Config saved");
    private static final Pattern BOARD_SAVED = Pattern.compile("Board saved");
    private static final Pattern BOOT_LINE = Pattern.compile("=== ChristmasMapper|Last reset:|WiFi: connecting|rst:0x|^ets ");

    private enum Conn { SEARCHING, NONE, UNKNOWN, PERMISSION, DENIED, OPENING, ASKING, BOOTING, READY, FAILED, LOST }

    private enum Job { IDLE, RUNNING, DONE, FAILED }

    /** A serial job; gets the link once, so pulling the cable mid-job cannot null it under its feet. */
    private interface IoJob {
        void run(EspLink link) throws IOException;
    }

    // Setup.
    private Settings s;
    private CodePlan plan;
    private FirmwareBundle bundle;           // the firmware in the app, null = none
    private String bundleError;              // the bundle exists but is broken
    private UsbManager usb;
    private final Handler main = new Handler(Looper.getMainLooper());
    private HandlerThread workerThread;
    private Handler worker;

    // Connection (UI thread, except where noted).
    private Conn conn = Conn.SEARCHING;
    private String chip = "", connError;
    private volatile EspSerial serial;
    private volatile EspLink link;           // used on the worker thread only
    private BoardInfo board;                 // what the board said last (null = not asked yet)
    private boolean busy;                    // a job is queued or running
    private volatile boolean jobRunning;     // worker: a job is in progress (the pump keeps out)
    private volatile long lastBootLineNs;
    private boolean permissionAsked;
    private boolean destroyed;

    // Steps.
    private int openStep = 1;
    private Job fw = Job.IDLE, wifi = Job.IDLE, chainsJob = Job.IDLE, boardJob = Job.IDLE;
    private EspFlasher.Phase fwPhase;
    private int fwPercent = -1;
    private String fwMessage, fwTip, wifiMessage, chainsMessage, findMessage, boardMessage;
    private boolean settingBoard;            // the radio is being set from the board's answer, not by a tap
    private boolean scanning, finding, phoneSsidRequested, phoneSsidAsked, settingSsid, ssidTyped;
    private List<BoardInfo.Network> networks;
    private volatile EspFlasher flasher;

    // Log.
    private final ArrayDeque<String> log = new ArrayDeque<>();
    private boolean logVisible, logPosted;

    // Views.
    private ScrollView scroll;
    private final View[] headers = new View[5], bodies = new View[5];
    private TextView connStatus, connDetail, findResult, fwInApp, fwOnBoard, fwStatus, fwTipView, scanStatus,
            wifiStatus, wifiDetail, chainsStatus, doneHeadline, doneSummary, logView;
    private View connDot, wifiDot, wifiStatusRow, logCard;
    private Button connect, findNet, fwButton, scan, usePhone, wifiConnect, chainsSave;
    private ProgressBar fwProgress;
    private EditText ssidField, passwordField;
    private LinearLayout networkList;
    private PinoutView pinout;
    private RadioGroup boardPick;
    private TextView boardStatus, wiringDomraem;
    private ChainEditor editor;

    // ---------------------------------------------------------------- lifecycle

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        setContentView(R.layout.activity_controller);
        try {
            plan = CodePlan.load(this);
        } catch (Exception e) {
            Log.w(TAG, "code plan: " + e);
        }
        s = Settings.load(this, plan);
        usb = (UsbManager) getSystemService(USB_SERVICE);
        workerThread = new HandlerThread("esp");
        workerThread.start();
        worker = new Handler(workerThread.getLooper());

        bindViews();
        try {
            bundle = FirmwareBundle.fromAssets(getAssets());
        } catch (IOException e) {
            bundleError = e.getMessage();
            Log.w(TAG, "firmware bundle: " + e);
        }

        registerReceivers();
        if (Build.VERSION.SDK_INT >= 33)
            getOnBackInvokedDispatcher().registerOnBackInvokedCallback(OnBackInvokedDispatcher.PRIORITY_DEFAULT, this::onBack);

        prefillWifi();
        render();
        findDevice();
    }

    @Override
    protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent);
        setIntent(intent);
        findDevice();            // opened again by plugging the board in
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (serial == null && !busy) findDevice();
    }

    @Override
    protected void onPause() {
        super.onPause();
        s.save(this);
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        destroyed = true;
        EspFlasher f = flasher;
        if (f != null) f.cancel();
        try {
            unregisterReceiver(permissionReceiver);
            unregisterReceiver(plugReceiver);
        } catch (IllegalArgumentException ignored) {
        }
        main.removeCallbacksAndMessages(null);
        EspSerial sp = serial;
        serial = null;
        link = null;
        if (sp != null) sp.close();      // unblocks a job that waits for the board
        workerThread.quitSafely();
    }

    /**
     * The permission answer comes from our own PendingIntent: not exported. Plug/unplug are system
     * broadcasts. Before Android 13 there is no flag (and an outside "permission" broadcast would
     * only make findDevice() look again: it checks the permission itself).
     */
    @SuppressLint("UnspecifiedRegisterReceiverFlag")
    private void registerReceivers() {
        IntentFilter perm = new IntentFilter(ACTION_USB_PERMISSION);
        IntentFilter plug = new IntentFilter(UsbManager.ACTION_USB_DEVICE_ATTACHED);
        plug.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(permissionReceiver, perm, Context.RECEIVER_NOT_EXPORTED);
            registerReceiver(plugReceiver, plug, Context.RECEIVER_EXPORTED);
        } else {
            registerReceiver(permissionReceiver, perm);
            registerReceiver(plugReceiver, plug);
        }
    }

    // Android 10-12 only: from 13 on the OnBackInvokedCallback above gets the back gesture (no AndroidX here).
    @SuppressLint("GestureBackNavigation")
    @SuppressWarnings("deprecation")
    @Override
    public void onBackPressed() {
        onBack();
    }

    private void onBack() {
        if (fw == Job.RUNNING) {
            new AlertDialog.Builder(this)
                    .setTitle(R.string.flash_leave_title)
                    .setMessage(R.string.flash_leave_message)
                    .setNegativeButton(R.string.keep_going, null)
                    .setPositiveButton(R.string.flash_leave_confirm, (d, w) -> leave())
                    .show();
            return;
        }
        leave();
    }

    /** Back to the setup screen (started fresh if Android opened this screen for a plugged-in board). */
    private void leave() {
        s.save(this);
        if (isTaskRoot()) startActivity(new Intent(this, SetupActivity.class));
        finish();
    }

    private void bindViews() {
        scroll = findViewById(R.id.scroll);
        int[] hid = {R.id.step1Header, R.id.step2Header, R.id.step3Header, R.id.step4Header, R.id.step5Header};
        int[] bid = {R.id.step1Body, R.id.step2Body, R.id.step3Body, R.id.step4Body, R.id.step5Body};
        int[] titles = {R.string.step_connect, R.string.step_firmware, R.string.step_wifi, R.string.step_chains, R.string.step_done};
        for (int i = 0; i < 5; i++) {
            headers[i] = findViewById(hid[i]);
            bodies[i] = findViewById(bid[i]);
            ((TextView) headers[i].findViewById(R.id.stepTitle)).setText(titles[i]);
            final int step = i + 1;
            headers[i].setOnClickListener(v -> {
                openStep = openStep == step ? 0 : step;
                render();
            });
        }
        connStatus = findViewById(R.id.connStatus);
        connDetail = findViewById(R.id.connDetail);
        connDot = findViewById(R.id.connDot);
        connect = findViewById(R.id.connect);
        findNet = findViewById(R.id.findNet);
        findResult = findViewById(R.id.findResult);
        fwInApp = findViewById(R.id.fwInApp);
        fwOnBoard = findViewById(R.id.fwOnBoard);
        fwProgress = findViewById(R.id.fwProgress);
        fwStatus = findViewById(R.id.fwStatus);
        fwTipView = findViewById(R.id.fwTip);
        fwButton = findViewById(R.id.fwButton);
        ssidField = findViewById(R.id.ssid);
        passwordField = findViewById(R.id.password);
        scan = findViewById(R.id.scan);
        usePhone = findViewById(R.id.usePhone);
        scanStatus = findViewById(R.id.scanStatus);
        networkList = findViewById(R.id.networks);
        wifiConnect = findViewById(R.id.wifiConnect);
        wifiStatusRow = findViewById(R.id.wifiStatusRow);
        wifiDot = findViewById(R.id.wifiDot);
        wifiStatus = findViewById(R.id.wifiStatus);
        wifiDetail = findViewById(R.id.wifiDetail);
        pinout = findViewById(R.id.pinout);
        boardPick = findViewById(R.id.boardPick);
        boardStatus = findViewById(R.id.boardStatus);
        wiringDomraem = findViewById(R.id.wiringDomraem);
        chainsSave = findViewById(R.id.chainsSave);
        chainsStatus = findViewById(R.id.chainsStatus);
        doneHeadline = findViewById(R.id.doneHeadline);
        doneSummary = findViewById(R.id.doneSummary);
        logCard = findViewById(R.id.logCard);
        logView = findViewById(R.id.log);

        findViewById(R.id.back).setOnClickListener(v -> onBack());
        View menu = findViewById(R.id.menu);
        menu.setOnClickListener(v -> showMenu(menu));
        connect.setOnClickListener(v -> onConnectButton());
        findNet.setOnClickListener(v -> findOnNetwork());
        fwButton.setOnClickListener(v -> startFlash());
        scan.setOnClickListener(v -> scanNetworks());
        usePhone.setOnClickListener(v -> {
            phoneSsidRequested = true;
            readPhoneSsid(true);
        });
        findViewById(R.id.showPassword).setOnClickListener(v -> {
            boolean hidden = (passwordField.getInputType() & InputType.TYPE_TEXT_VARIATION_PASSWORD) != 0;
            passwordField.setInputType(InputType.TYPE_CLASS_TEXT
                    | (hidden ? InputType.TYPE_TEXT_VARIATION_VISIBLE_PASSWORD : InputType.TYPE_TEXT_VARIATION_PASSWORD));
            passwordField.setSelection(passwordField.getText().length());
        });
        wifiConnect.setOnClickListener(v -> connectWifi());
        Ui.onTextChanged(ssidField, () -> {
            if (!settingSsid) ssidTyped = true;
            renderWifi();
        });
        chainsSave.setOnClickListener(v -> saveChains());
        boardPick.setOnCheckedChangeListener((g, id) -> {
            if (!settingBoard) switchBoard(id == R.id.boardDomraem ? "domraem" : "devkit");
        });
        findViewById(R.id.backToSetup).setOnClickListener(v -> leave());

        editor = new ChainEditor(this, findViewById(R.id.chainEditor), plan, s, () -> {
            pinout.setChains(s.pins);
            if (chainsJob != Job.RUNNING) chainsJob = Job.IDLE;
            chainsMessage = null;
            render();
        });
        pinout.setChains(s.pins);

        View root = findViewById(R.id.root), content = findViewById(R.id.content);
        int side = Ui.dp(this, 18);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            boolean ime = in[4] > 0;
            root.setPadding(in[0], 0, in[2], ime ? in[4] : 0);
            content.setPadding(side, in[1] + Ui.dp(this, 6), side, (ime ? 0 : in[3]) + Ui.dp(this, 28));
            return insets;
        });
    }

    // ---------------------------------------------------------------- USB

    private final BroadcastReceiver permissionReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context c, Intent i) {
            UsbDevice d = deviceOf(i);
            boolean granted = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    || (d != null && usb.hasPermission(d));
            if (granted) {
                findDevice();
            } else if (serial == null) {
                conn = Conn.DENIED;
                render();
            }
        }
    };

    private final BroadcastReceiver plugReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context c, Intent i) {
            if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(i.getAction())) {
                UsbDevice d = deviceOf(i);
                EspSerial sp = serial;
                if (sp != null && d != null && d.getDeviceId() == sp.device().getDeviceId()) lost();
                else if (sp == null) findDevice();
                permissionAsked = false;
            } else if (serial == null && !busy) {
                permissionAsked = false;
                findDevice();
            }
        }
    };

    @SuppressWarnings("deprecation")
    private static UsbDevice deviceOf(Intent i) {
        return Build.VERSION.SDK_INT >= 33 ? i.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice.class)
                : i.getParcelableExtra(UsbManager.EXTRA_DEVICE);
    }

    /** Looks for a USB-serial bridge; asks for permission once; opens it when allowed. */
    private void findDevice() {
        if (destroyed || serial != null || busy) return;
        List<UsbSerialDriver> drivers = EspSerial.find(usb);
        if (drivers.isEmpty()) {
            Map<String, UsbDevice> all = usb.getDeviceList();
            if (!all.isEmpty()) {
                chip = EspSerial.chipName(all.values().iterator().next());
                conn = Conn.UNKNOWN;
            } else {
                conn = Conn.NONE;
            }
            render();
            return;
        }
        UsbSerialDriver driver = drivers.get(0);
        UsbDevice d = driver.getDevice();
        chip = EspSerial.chipName(d);
        if (!usb.hasPermission(d)) {
            if (!permissionAsked) {
                permissionAsked = true;
                conn = Conn.PERMISSION;
                requestPermission(d);
            } else if (conn != Conn.DENIED) {
                conn = Conn.PERMISSION;      // the dialog is (or was) up; its answer comes as a broadcast
            }
            render();
            return;
        }
        open(driver);
    }

    private void requestPermission(UsbDevice d) {
        // Mutable: UsbManager adds the device and the answer as extras. Explicit (package set),
        // which Android 14+ requires for a mutable PendingIntent.
        Intent i = new Intent(ACTION_USB_PERMISSION).setPackage(getPackageName());
        int flags = Build.VERSION.SDK_INT >= 31 ? PendingIntent.FLAG_MUTABLE : 0;
        usb.requestPermission(d, PendingIntent.getBroadcast(this, 0, i, flags));
    }

    private void open(UsbSerialDriver driver) {
        conn = Conn.OPENING;
        connError = null;
        busy = true;
        render();
        worker.post(() -> {
            try {
                EspSerial sp = EspSerial.open(usb, driver, EspFlasher.ROM_BAUD, e -> main.post(this::lost));
                EspLink l = new EspLink(sp);
                l.setListener(this::onLine);
                serial = sp;
                link = l;
                if (destroyed) {
                    sp.close();
                    return;
                }
                worker.removeCallbacks(pump);
                worker.postDelayed(pump, 400);
                jobRunning = true;
                try {
                    identify(l, false);
                } finally {
                    jobRunning = false;
                }
            } catch (IOException e) {
                Log.w(TAG, "open", e);
                main.post(() -> {
                    if (serial == null) {
                        conn = Conn.FAILED;
                        connError = e.getMessage();
                    }
                });
            }
            main.post(() -> {
                busy = false;
                render();
            });
        });
    }

    /** The cable was pulled (or the port failed). */
    private void lost() {
        EspSerial sp = serial;
        serial = null;
        link = null;
        if (sp != null) sp.close();
        conn = Conn.LOST;
        permissionAsked = false;
        render();
    }

    private void onConnectButton() {
        switch (conn) {
            case READY:
            case ASKING:
            case BOOTING:
                startJob(l -> identify(l, false));
                break;
            case PERMISSION:
            case DENIED:
                permissionAsked = false;
                findDevice();
                break;
            default:
                findDevice();
        }
    }

    // ---------------------------------------------------------------- worker jobs

    /** Runs a serial job on the worker; busy until it is done. */
    private void startJob(IoJob job) {
        if (busy || link == null) return;
        busy = true;
        render();
        worker.post(() -> {
            jobRunning = true;
            try {
                EspLink l = link;
                if (l != null) job.run(l);
            } catch (PortClosedException e) {
                main.post(this::lost);
            } catch (IOException | RuntimeException e) {
                Log.w(TAG, "job", e);
                main.post(() -> addLog("! " + e));
            } finally {
                jobRunning = false;
                main.post(() -> {
                    busy = false;
                    render();
                });
            }
        });
    }

    /** Between jobs: reads what the board prints, so the log is live and restarts are noticed. */
    private final Runnable pump = new Runnable() {
        @Override
        public void run() {
            EspLink l = link;
            if (l == null) return;
            if (!jobRunning) {
                try {
                    l.drain();
                } catch (IOException e) {
                    // a closed port is reported by EspSerial's listener
                }
            }
            worker.postDelayed(this, 400);
        }
    };

    /** Every line in either direction (worker thread). */
    private void onLine(String line, boolean out) {
        if (!out && BOOT_LINE.matcher(line).find()) lastBootLineNs = System.nanoTime();
        String shown = out ? "> " + maskPassword(line) : line;
        Log.d(TAG, (out ? "> " : "< ") + maskPassword(line));   // the serial traffic is also in logcat
        main.post(() -> addLog(shown));
        if (out) return;
        Matcher ok = WIFI_RESULT.matcher(line);
        if (ok.find() && ok.group(1) != null) {
            String ip = ok.group(1);
            main.post(() -> {
                if (board != null) board.ip = ip;
            });
        }
        if (jobRunning) return;
        // The board restarted by itself (EN button, crash): read it again once it is up.
        if (EspFlasher.BANNER.matcher(line).find()) {
            main.post(() -> startJob(l -> identify(l, true)));
        } else if (BoardInfo.VERSION_REPLY.matcher(line).find()) {
            // A late answer: the firmware was still in its WiFi wait when it was asked.
            main.post(() -> {
                if (board == null || !board.answered()) startJob(l -> identify(l, false));
            });
        }
    }

    private static String maskPassword(String cmd) {
        return cmd.startsWith("wifi ") ? cmd.replaceAll("pass=[^;]*", "pass=•••") : cmd;
    }

    /**
     * Asks "v", then "st" (and "cfg" if st had no chains). Right after a reset the firmware is
     * busy connecting to WiFi for up to 10 s and answers afterwards, so then it waits longer.
     */
    private void identify(EspLink l, boolean afterReset) throws IOException {
        main.post(() -> {
            conn = afterReset ? Conn.BOOTING : Conn.ASKING;
            render();
        });
        long start = System.nanoTime();
        long until = start + (afterReset ? 15_000 : 4_500) * 1_000_000L;
        boolean waitedForBoot = afterReset;
        BoardInfo b = null;
        while (b == null && System.nanoTime() < until && !destroyed) {
            if (l.request("v", BoardInfo.VERSION_REPLY, 1300) != null) {
                b = BoardInfo.fromVersion(l.lastLine());
            } else if (!waitedForBoot && lastBootLineNs > start - 3_000_000_000L) {
                waitedForBoot = true;             // it is starting up: give it time
                until = System.nanoTime() + 13_000_000_000L;
                main.post(() -> {
                    conn = Conn.BOOTING;
                    render();
                });
            }
        }
        if (b == null) {
            b = new BoardInfo();                  // nothing answered: no (known) firmware
        } else {
            if (l.request("st", BoardInfo.STATUS_REPLY, 2000) != null) b.applyStatus(l.lastLine());
            if (LIVEMAP.equals(b.fw) && !b.chainsKnown && l.request("cfg", BoardInfo.CONFIG_REPLY, 1500) != null)
                b.applyConfig(l.lastLine());
            probe(b);
        }
        BoardInfo result = b;
        main.post(() -> {
            if (serial == null) return;
            board = result;
            conn = Conn.READY;
            remember(result);
            // An old failure is history once the board shows that step is fine now.
            if (fw == Job.FAILED && firmwareOk()) fw = Job.IDLE;
            if (wifi == Job.FAILED && wifiOk()) wifi = Job.IDLE;
            if (chainsJob == Job.FAILED && chainsOk()) {
                chainsJob = Job.IDLE;
                chainsMessage = null;
            }
            openFirstNeeded();
            prefillWifi();
            render();
        });
    }

    /** Can the phone reach the board over the network? Its WiFi may be another one than the phone's. */
    private static void probe(BoardInfo b) {
        if (b.wifiConnected()) b.reachable = Udp.sendSync(b.ip, "v", 2) != null;
    }

    /** What the board said goes into the settings: firmware seen, and its address once it is on WiFi. */
    private void remember(BoardInfo b) {
        if (b.fw != null) {
            s.espFw = b.fw;
            s.espBuild = b.build != null ? b.build : "";
        }
        if (b.wifiConnected()) s.host = b.ip;
        if (b.board != null && !b.board.equals(s.board)) {
            s.board = b.board;
            editor.rebuild();        // the pin names are the board's
        }
        if (b.ssid != null && !b.ssid.isEmpty()) s.wifiSsid = b.ssid;
        s.save(this);
    }

    // ---- firmware

    private void startFlash() {
        if (busy || link == null || serial == null || bundle == null) return;
        fw = Job.RUNNING;
        fwPhase = EspFlasher.Phase.BOOTLOADER;
        fwPercent = -1;
        fwMessage = null;
        fwTip = null;
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        FirmwareBundle b = bundle;
        startJob(link -> {
            EspSerial sp = serial;
            if (sp == null) return;
            int[] lastPct = {-1};
            EspFlasher f = new EspFlasher(sp, new EspFlasher.Listener() {
                @Override
                public void phase(EspFlasher.Phase p) {
                    main.post(() -> {
                        fwPhase = p;
                        renderFirmware();
                    });
                }

                @Override
                public void progress(long done, long total) {
                    int pct = (int) (100 * done / Math.max(1, total));
                    if (pct == lastPct[0]) return;
                    lastPct[0] = pct;
                    main.post(() -> {
                        fwPercent = pct;
                        renderFirmware();
                    });
                }

                @Override
                public void log(String line) {
                    main.post(() -> addLog("· " + line));
                }
            });
            flasher = f;
            EspFlasher.Result result = null;
            FlashException error = null;
            try {
                result = f.flash(b);
            } catch (FlashException e) {
                error = e;
            } finally {
                flasher = null;
                link.reset();
            }
            EspFlasher.Result r = result;
            FlashException err = error;
            main.post(() -> {
                getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
                if (r != null) {
                    fw = Job.DONE;
                    fwMessage = getString(R.string.fw_done_detail, b.label(), Math.max(1, Math.round(r.millis / 1000f)));
                    BoardInfo fresh = new BoardInfo();
                    fresh.fw = b.name;
                    fresh.build = r.build != null ? r.build : b.build;
                    board = fresh;
                    s.espFw = b.name;
                    s.espBuild = b.build;
                    s.save(this);
                } else {
                    fw = Job.FAILED;
                    explain(err);
                }
                render();
            });
            if (err != null && err.kind == FlashException.Kind.USB) throw new PortClosedException(err.detail);
            if (err == null || err.kind != FlashException.Kind.CANCELLED) identify(link, r != null);
        });
    }

    private void explain(FlashException e) {
        Log.w(TAG, "flash: " + e.getMessage());
        addLog("! " + e.getMessage());
        fwTip = null;
        switch (e.kind) {
            case NO_BOOTLOADER:
                fwMessage = getString(R.string.fw_err_bootloader);
                fwTip = getString(R.string.fw_tip_boot);
                break;
            case WRONG_CHIP:
                fwMessage = getString(R.string.fw_err_chip, e.detail);
                break;
            case VERIFY:
                fwMessage = getString(R.string.fw_err_verify);
                break;
            case NO_BOOT:
                fwMessage = getString(R.string.fw_err_no_boot);
                fwTip = getString(R.string.fw_tip_press_en);
                break;
            case WRONG_BUILD:
                fwMessage = getString(R.string.fw_err_wrong_build, e.detail);
                break;
            case USB:
                fwMessage = getString(R.string.fw_err_usb);
                break;
            case CANCELLED:
                fwMessage = getString(R.string.fw_err_cancelled);
                break;
            default:
                fwMessage = getString(R.string.fw_err_link);
        }
    }

    // ---- WiFi

    /**
     * Fills in the network name unless the user typed one: the board's network, else the last one
     * used, else (once, if location is allowed) the phone's. The remembered password comes along.
     */
    private void prefillWifi() {
        if (ssidTyped || ssidField == null) return;
        String ssid = board != null && board.ssid != null && !board.ssid.isEmpty() ? board.ssid : s.wifiSsid;
        if (ssid != null && !ssid.isEmpty()) {
            if (!ssid.equals(ssidField.getText().toString())) setSsid(ssid);
        } else if (!phoneSsidAsked
                && checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
            phoneSsidAsked = true;
            readPhoneSsid(false);
        }
    }

    private void setSsid(String ssid) {
        settingSsid = true;
        ssidField.setText(ssid);
        ssidField.setSelection(ssid.length());
        settingSsid = false;
        String saved = Settings.password(this, ssid);
        if (!saved.isEmpty()) passwordField.setText(saved);
    }

    /** The phone's own network name. Android hands it out only with the location permission. */
    private void readPhoneSsid(boolean askPermission) {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            if (askPermission) {
                requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION,
                        Manifest.permission.ACCESS_COARSE_LOCATION}, REQ_LOCATION);
            }
            return;
        }
        if (Build.VERSION.SDK_INT >= 31) {
            ConnectivityManager cm = getSystemService(ConnectivityManager.class);
            NetworkRequest req = new NetworkRequest.Builder().addTransportType(NetworkCapabilities.TRANSPORT_WIFI).build();
            boolean[] got = {false};
            ConnectivityManager.NetworkCallback cb = new ConnectivityManager.NetworkCallback(
                    ConnectivityManager.NetworkCallback.FLAG_INCLUDE_LOCATION_INFO) {
                @Override
                public void onCapabilitiesChanged(Network n, NetworkCapabilities caps) {
                    if (caps.getTransportInfo() instanceof WifiInfo) {
                        String ssid = cleanSsid(((WifiInfo) caps.getTransportInfo()).getSSID());
                        main.post(() -> {
                            if (!got[0]) {
                                got[0] = true;
                                gotPhoneSsid(ssid);
                            }
                        });
                    }
                }
            };
            try {
                cm.registerNetworkCallback(req, cb);
            } catch (RuntimeException e) {
                gotPhoneSsid(null);
                return;
            }
            main.postDelayed(() -> {
                try {
                    cm.unregisterNetworkCallback(cb);
                } catch (RuntimeException ignored) {
                }
                if (!got[0]) {
                    got[0] = true;
                    gotPhoneSsid(null);
                }
            }, 2500);
        } else {
            WifiManager wm = (WifiManager) getApplicationContext().getSystemService(WIFI_SERVICE);
            @SuppressWarnings("deprecation") WifiInfo info = wm != null ? wm.getConnectionInfo() : null;
            gotPhoneSsid(info != null ? cleanSsid(info.getSSID()) : null);
        }
    }

    private static String cleanSsid(String ssid) {
        if (ssid == null || ssid.isEmpty() || ssid.equals(WifiManager.UNKNOWN_SSID)) return null;
        if (ssid.length() >= 2 && ssid.startsWith("\"") && ssid.endsWith("\"")) return ssid.substring(1, ssid.length() - 1);
        return ssid;   // not quoted = hex, rare; shown as it is
    }

    private void gotPhoneSsid(String ssid) {
        if (destroyed) return;
        if (ssid != null) {
            if (phoneSsidRequested || ssidField.getText().length() == 0) setSsid(ssid);
            if (phoneSsidRequested) ssidTyped = true;
            scanStatus.setVisibility(View.GONE);
        } else if (phoneSsidRequested) {
            scanStatus.setText(R.string.wifi_phone_unknown);
            scanStatus.setVisibility(View.VISIBLE);
        }
        phoneSsidRequested = false;
        renderWifi();
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        super.onRequestPermissionsResult(code, perms, results);
        if (code != REQ_LOCATION) return;
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED)
            readPhoneSsid(false);
        else
            gotPhoneSsid(null);
    }

    private void scanNetworks() {
        if (busy || !boardRunsLivemap()) return;
        scanning = true;
        networks = null;
        scanStatus.setText(R.string.wifi_scanning);
        scanStatus.setVisibility(View.VISIBLE);
        startJob(link -> {
            List<BoardInfo.Network> found = null;
            if (link.request("scan", BoardInfo.SCAN_REPLY, 9000) != null) found = BoardInfo.parseScan(link.lastLine());
            List<BoardInfo.Network> result = found;
            main.post(() -> {
                scanning = false;
                networks = result != null ? result : new ArrayList<>();
                scanStatus.setText(result == null ? getString(R.string.wifi_no_reply)
                        : result.isEmpty() ? getString(R.string.wifi_scan_none) : getString(R.string.wifi_scan_caption));
                fillNetworks();
                render();
            });
        });
    }

    private void fillNetworks() {
        networkList.removeAllViews();
        if (networks == null || networks.isEmpty()) {
            networkList.setVisibility(View.GONE);
            return;
        }
        LayoutInflater inflater = getLayoutInflater();
        for (BoardInfo.Network n : networks) {
            View row = inflater.inflate(R.layout.item_network, networkList, false);
            ((SignalView) row.findViewById(R.id.bars)).setRssi(n.rssi);
            ((TextView) row.findViewById(R.id.ssid)).setText(n.ssid);
            ((TextView) row.findViewById(R.id.dbm)).setText(getString(R.string.wifi_signal, NetFinder.dbm(n.rssi), quality(n.rssi)));
            row.setOnClickListener(v -> {
                setSsid(n.ssid);
                ssidTyped = true;            // the user chose it: keep it
                passwordField.requestFocus();
            });
            networkList.addView(row);
        }
        networkList.setVisibility(View.VISIBLE);
    }

    private String quality(int rssi) {
        int q = SignalView.quality(rssi);
        return getString(q == 2 ? R.string.wifi_good : q == 1 ? R.string.wifi_fair : R.string.wifi_weak);
    }

    private void connectWifi() {
        if (busy || !boardRunsLivemap()) return;
        String ssid = ssidField.getText().toString().trim();
        String pass = passwordField.getText().toString();
        if (ssid.isEmpty()) {
            wifi = Job.FAILED;
            wifiMessage = getString(R.string.wifi_need_ssid);
            renderWifi();
            return;
        }
        Settings.savePassword(this, ssid, pass);
        s.wifiSsid = ssid;
        s.save(this);
        hideKeyboard();
        wifi = Job.RUNNING;
        wifiMessage = getString(R.string.wifi_connecting, ssid);
        startJob(link -> {
            String cmd = "wifi ssid=" + b64(ssid) + ";pass=" + b64(pass);
            Matcher m = link.request(cmd, WIFI_REPLY, 3000);
            boolean ok = false;
            String failReason = null;
            BoardInfo st = null;
            if (m != null && !m.group(0).startsWith("wifi:")) {
                // The firmware reports "no connection after 30 s ... still trying" and keeps trying; mesh
                // access points have taken 15-20 s to let the board in, so wait for a late "WiFi OK" too.
                long deadline = System.nanoTime() + 45_000_000_000L;
                Matcher r = m.group(1) != null || m.group(2) != null ? m : null;
                while (true) {
                    if (r == null) r = link.waitFor(WIFI_RESULT, Math.max(0, (deadline - System.nanoTime()) / 1_000_000L));
                    if (r == null) break;
                    if (r.group(1) != null) {
                        failReason = null;
                        break;
                    }
                    failReason = r.group(2).trim();
                    if (!failReason.startsWith("no connection") || System.nanoTime() >= deadline) break;
                    r = null;   // not final: keep listening
                }
                ok = r != null && r.group(1) != null;
                // Ask for the truth: the first "WiFi OK" can be the old connection on its way down.
                if (ok) sleep(600);
                if (link.request("st", BoardInfo.STATUS_REPLY, 2500) != null) {
                    st = new BoardInfo();
                    st.applyStatus(link.lastLine());
                    probe(st);
                }
            }
            boolean replied = m != null;
            boolean joined = st != null ? st.wifiConnected() && ssid.equals(st.ssid) : ok;
            boolean connected = joined && (st == null || !Boolean.FALSE.equals(st.reachable));
            boolean unreachable = joined && !connected;
            BoardInfo status = st;
            String reason = failReason;
            main.post(() -> {
                if (board != null && status != null) {
                    board.ssid = status.ssid;
                    board.ip = status.ip;
                    board.rssi = status.rssi;
                    board.reachable = status.reachable;
                }
                if (connected && board != null && board.wifiConnected()) {
                    wifi = Job.DONE;
                    s.host = board.ip;
                    s.wifiSsid = ssid;
                    s.save(this);
                    openFirstNeeded();
                } else {
                    wifi = Job.FAILED;
                    wifiMessage = !replied ? getString(R.string.wifi_no_reply)
                            : unreachable ? getString(R.string.wifi_unreachable, ssid, status != null ? status.ip : "")
                            : reason != null && reason.startsWith("network not found") ? getString(R.string.wifi_not_found, ssid)
                            : reason != null && reason.startsWith("wrong password") ? getString(R.string.wifi_wrong_password, ssid)
                            : getString(R.string.wifi_failed, ssid);
                }
                render();
            });
        });
    }

    private String signalText(int rssi) {
        String t = getString(R.string.wifi_signal, NetFinder.dbm(rssi), quality(rssi));
        if (SignalView.quality(rssi) == 0) t += "\n" + getString(R.string.wifi_weak_tip);
        return t;
    }

    private static String b64(String s) {
        return Base64.getEncoder().encodeToString(s.getBytes(StandardCharsets.UTF_8));
    }

    private void hideKeyboard() {
        View f = getCurrentFocus();
        InputMethodManager imm = getSystemService(InputMethodManager.class);
        if (f != null && imm != null) imm.hideSoftInputFromWindow(f.getWindowToken(), 0);
    }

    // ---- chains

    /** "board <name>": the firmware keeps it in flash, restarts and offers that board's pins. */
    private void switchBoard(String name) {
        if (busy || !boardRunsLivemap()) {
            render();   // puts the radio back
            return;
        }
        if (board != null && name.equals(board.board)) return;
        boardJob = Job.RUNNING;
        boardMessage = getString(R.string.board_switching);
        startJob(link -> {
            boolean saved = link.request("board " + name, BOARD_SAVED, 3000) != null;
            if (saved) {
                link.waitFor(EspFlasher.BANNER, 10_000);
                link.waitFor(BoardInfo.CONFIG_REPLY, 3000);
            }
            main.post(() -> {
                boardJob = saved ? Job.DONE : Job.FAILED;
                boardMessage = saved ? null : getString(R.string.board_switch_failed);
                chainsJob = Job.IDLE;
                chainsMessage = null;
                render();
            });
            if (saved) identify(link, true);
        });
    }

    private void saveChains() {
        if (busy || !boardRunsLivemap() || !editor.valid()) return;
        String spec = s.chainsText();
        int[] pins = s.pins.clone(), counts = s.counts.clone();
        hideKeyboard();
        chainsJob = Job.RUNNING;
        chainsMessage = getString(R.string.chains_saving);
        startJob(link -> {
            boolean saved = link.request("cfg " + spec, CONFIG_SAVED, 3000) != null;
            BoardInfo after = null;
            // It restarts: the banner, then the configuration it actually took, as JSON.
            if (saved && link.waitFor(EspFlasher.BANNER, 10_000) != null
                    && link.waitFor(BoardInfo.CONFIG_REPLY, 3000) != null) {
                after = new BoardInfo();
                after.applyConfig(link.lastLine());
            }
            BoardInfo took = after;
            main.post(() -> {
                if (!saved) {
                    chainsJob = Job.FAILED;
                    chainsMessage = getString(R.string.chains_failed);
                } else {
                    chainsJob = Job.DONE;
                    chainsMessage = getString(R.string.chains_saved);
                    if (took != null && board != null) {
                        board.pins = took.pins;
                        board.counts = took.counts;
                        board.chainsKnown = true;
                        if (!took.sameChains(pins, counts)) {
                            chainsJob = Job.FAILED;
                            chainsMessage = getString(R.string.chains_accepted, chainsLabel(took.pins, took.counts));
                        }
                    }
                }
                render();
            });
            if (saved) identify(link, true);
        });
    }

    private String chainsLabel(int[] pins, int[] counts) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < pins.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(ChainEditor.pinName(pins[i], s.board)).append(": ").append(counts[i]);
        }
        return sb.toString();
    }

    // ---- network

    private void findOnNetwork() {
        if (finding) return;
        finding = true;
        findMessage = getString(R.string.finding);
        render();
        NetFinder.run(this, (f, text) -> {
            finding = false;
            findMessage = text;
            if (f != null) {
                s.host = f.ip;
                if (f.fw != null) s.espFw = f.fw;
                if (f.build != null) s.espBuild = f.build;
                s.save(this);
            }
            render();
        });
    }

    // ---- menu

    private void showMenu(View anchor) {
        PopupMenu menu = new PopupMenu(this, anchor);
        Menu m = menu.getMenu();
        m.add(Menu.NONE, 1, 1, R.string.menu_find);
        m.add(Menu.NONE, 2, 2, R.string.menu_install_anyway).setEnabled(!busy && serial != null && bundle != null);
        m.add(Menu.NONE, 3, 3, R.string.menu_restart).setEnabled(!busy && serial != null);
        m.add(Menu.NONE, 4, 4, logVisible ? R.string.menu_log_hide : R.string.menu_log_show);
        menu.setOnMenuItemClickListener(item -> {
            switch (item.getItemId()) {
                case 1:
                    openStep = 1;
                    findOnNetwork();
                    break;
                case 2:
                    openStep = 2;
                    startFlash();
                    break;
                case 3:
                    startJob(link -> {
                        EspSerial sp = serial;
                        if (sp == null) return;
                        EspFlasher.hardReset(sp);
                        identify(link, true);
                    });
                    break;
                case 4:
                    logVisible = !logVisible;
                    renderLog();
                    if (logVisible) scroll.post(() -> scroll.smoothScrollTo(0, logCard.getTop()));
                    break;
                default:
                    return false;
            }
            return true;
        });
        menu.show();
    }

    // ---- log

    private void addLog(String line) {
        log.addLast(line);
        while (log.size() > LOG_LINES) log.removeFirst();
        if (logVisible && !logPosted) {
            logPosted = true;
            main.postDelayed(() -> {
                logPosted = false;
                renderLog();
            }, 200);
        }
    }

    private void renderLog() {
        logCard.setVisibility(logVisible ? View.VISIBLE : View.GONE);
        if (logVisible) logView.setText(String.join("\n", log));
    }

    // ---------------------------------------------------------------- state → screen

    /** On the cable and asked at least once (the last answer stays valid while it is read again). */
    private boolean connected() {
        return serial != null && board != null && conn != Conn.LOST && conn != Conn.FAILED;
    }

    private boolean boardRunsLivemap() {
        return connected() && board != null && LIVEMAP.equals(board.fw);
    }

    private boolean firmwareOk() {
        if (!boardRunsLivemap()) return false;
        return bundle == null || bundle.build.equals(board.build);
    }

    private boolean wifiOk() {
        return boardRunsLivemap() && board.wifiConnected() && !Boolean.FALSE.equals(board.reachable);
    }

    private boolean chainsOk() {
        return boardRunsLivemap() && board.sameChains(s.pins, s.counts);
    }

    private void openFirstNeeded() {
        if (!connected()) openStep = 1;
        else if (!firmwareOk()) openStep = 2;
        else if (!wifiOk()) openStep = 3;
        else if (!chainsOk()) openStep = 4;
        else openStep = 5;
    }

    private void render() {
        editor.setUsablePins(board != null ? board.usablePins : null);
        if (destroyed) return;
        boolean[] done = {connected() && board != null, firmwareOk(), wifiOk(), chainsOk(), false};
        done[4] = done[0] && done[1] && done[2] && done[3];
        boolean[] problem = {
                conn == Conn.FAILED || conn == Conn.LOST || conn == Conn.DENIED || conn == Conn.UNKNOWN,
                fw == Job.FAILED || bundleError != null,
                wifi == Job.FAILED,
                chainsJob == Job.FAILED || !editor.valid(),
                false};
        String[] summaries = {summaryConnect(), summaryFirmware(), summaryWifi(), summaryChains(), null};
        for (int i = 0; i < 5; i++) renderHeader(i, done[i], problem[i], summaries[i]);
        renderConnect();
        renderFirmware();
        renderWifi();
        renderChains();
        renderDone(done[4]);
        renderLog();
    }

    private void renderHeader(int i, boolean done, boolean problem, String summary) {
        boolean open = openStep == i + 1;
        View h = headers[i];
        TextView num = h.findViewById(R.id.stepNumber), sum = h.findViewById(R.id.stepSummary);
        ImageView chevron = h.findViewById(R.id.stepChevron);
        if (done && !problem) {
            num.setBackgroundResource(R.drawable.step_circle_done);
            num.setText("✓");
            num.setTextColor(getColor(R.color.text));
        } else if (problem) {
            num.setBackgroundResource(R.drawable.step_circle_warn);
            num.setText("!");
            num.setTextColor(getColor(R.color.amber));
        } else if (open) {
            num.setBackgroundResource(R.drawable.step_circle_active);
            num.setText(String.valueOf(i + 1));
            num.setTextColor(getColor(R.color.text_on_accent));
        } else {
            num.setBackgroundResource(R.drawable.step_circle_pending);
            num.setText(String.valueOf(i + 1));
            num.setTextColor(getColor(R.color.text_dim));
        }
        boolean showSummary = summary != null && !summary.isEmpty() && !open;
        sum.setText(summary);
        sum.setVisibility(showSummary ? View.VISIBLE : View.GONE);
        chevron.setRotation(open ? 180 : 0);
        bodies[i].setVisibility(open ? View.VISIBLE : View.GONE);
    }

    private String firmwareLabel(BoardInfo b) {
        if (b == null || b.fw == null) return getString(R.string.fw_none);
        return b.fw + (b.build != null ? " " + b.build : "");
    }

    private String summaryConnect() {
        if (connected() && conn == Conn.READY) {
            return board.answered() ? getString(R.string.board_connected, chip, firmwareLabel(board))
                    : getString(R.string.board_no_reply, chip);
        }
        return connText();
    }

    private String summaryFirmware() {
        if (fw == Job.RUNNING) return phaseText();
        if (bundle == null) return getString(R.string.fw_missing_in_app);
        if (!connected() || board == null) return getString(R.string.fw_in_app, bundle.label());
        if (firmwareOk()) return firmwareLabel(board);
        return getString(R.string.fw_in_app, bundle.label());
    }

    /** "Ethernet · 10.0.0.60" or "WiFi “MyNetwork” · 10.0.0.52 · −70 dBm". */
    private String netLine(BoardInfo b) {
        return b.ethernet() ? getString(R.string.board_eth_on, b.ip)
                : getString(R.string.board_wifi_on, b.ssid, b.ip, NetFinder.dbm(b.rssi));
    }

    private String summaryWifi() {
        if (wifiOk()) return netLine(board);
        if (boardRunsLivemap()) return getString(R.string.board_wifi_off);
        return null;
    }

    private String summaryChains() {
        String text = getString(R.string.chains_summary,
                getResources().getQuantityString(R.plurals.chains_count, s.pins.length, s.pins.length), s.total());
        if (chainsOk()) text += " ✓";
        else if (boardRunsLivemap()) text += " · " + getString(R.string.chains_not_on_board);
        return text;
    }

    private String connText() {
        switch (conn) {
            case SEARCHING: return getString(R.string.usb_searching);
            case NONE: return getString(R.string.usb_none);
            case UNKNOWN: return getString(R.string.usb_unknown, chip);
            case PERMISSION: return getString(R.string.usb_permission, chip);
            case DENIED: return getString(R.string.usb_denied, chip);
            case OPENING: return getString(R.string.usb_opening, chip);
            case ASKING: return getString(R.string.board_asking, chip);
            case BOOTING: return getString(R.string.board_booting, chip);
            case FAILED: return getString(R.string.usb_open_failed, String.valueOf(connError));
            case LOST: return getString(R.string.usb_lost);
            default: return "";
        }
    }

    private void renderConnect() {
        int dot;
        String status, detail = null;
        if (connected() && conn == Conn.READY) {
            if (board.answered()) {
                dot = R.color.green_bright;
                status = LIVEMAP.equals(board.fw) ? getString(R.string.board_connected, chip, firmwareLabel(board))
                        : getString(R.string.board_other, chip, board.version != null ? board.version : board.fw);
                List<String> lines = new ArrayList<>();
                if (board.statusKnown) {
                    lines.add(board.wifiConnected() ? netLine(board) : getString(R.string.board_wifi_off));
                }
                if (board.chainsKnown) {
                    lines.add(getString(R.string.board_chains, chainsLabel(board.pins, board.counts)));
                }
                if (!lines.isEmpty()) detail = String.join("\n", lines);
            } else {
                dot = R.color.amber;
                status = getString(R.string.board_no_reply, chip);
            }
        } else {
            status = connText();
            dot = conn == Conn.FAILED || conn == Conn.LOST || conn == Conn.DENIED ? R.color.red
                    : conn == Conn.NONE || conn == Conn.UNKNOWN ? R.color.text_dim : R.color.accent;
        }
        connStatus.setText(status);
        connDot.setBackgroundTintList(ColorStateList.valueOf(getColor(dot)));
        connDetail.setText(detail);
        connDetail.setVisibility(detail != null ? View.VISIBLE : View.GONE);

        int text;
        boolean enabled = !busy, primary = true;
        switch (conn) {
            case READY:
                text = R.string.connect_reread;
                primary = false;
                break;
            case PERMISSION:
            case DENIED:
                text = R.string.connect_allow;
                break;
            case OPENING:
            case ASKING:
            case BOOTING:
                text = R.string.connecting;
                enabled = false;
                break;
            case NONE:
            case UNKNOWN:
                text = R.string.connect_search;
                break;
            case FAILED:
            case LOST:
                text = R.string.retry;
                break;
            default:
                text = R.string.connect;
        }
        connect.setText(text);
        connect.setEnabled(enabled);
        Ui.primary(connect, primary);

        findNet.setEnabled(!finding);
        findResult.setText(findMessage);
        findResult.setVisibility(findMessage != null ? View.VISIBLE : View.GONE);
    }

    private String phaseText() {
        if (fwPhase == null) return getString(R.string.fw_installing);
        switch (fwPhase) {
            case BOOTLOADER: return getString(R.string.fw_phase_bootloader);
            case CONNECTING: return getString(R.string.fw_phase_connecting);
            case BAUD: return getString(R.string.fw_phase_baud);
            case ERASE: return getString(R.string.fw_phase_erase);
            case WRITE: return getString(R.string.fw_phase_write, Math.max(0, fwPercent));
            case VERIFY: return getString(R.string.fw_phase_verify);
            case RESTART: return getString(R.string.fw_phase_restart);
            default: return getString(R.string.fw_done);
        }
    }

    private void renderFirmware() {
        if (destroyed) return;
        ((TextView) headers[1].findViewById(R.id.stepSummary)).setText(summaryFirmware());
        fwInApp.setText(bundleError != null ? getString(R.string.fw_bad_bundle, bundleError)
                : bundle != null ? getString(R.string.fw_in_app, bundle.label()) : getString(R.string.fw_missing_in_app));
        fwInApp.setTextColor(getColor(bundleError != null ? R.color.red_text : R.color.text));
        String onBoard = !connected() || board == null ? getString(R.string.fw_unknown) : firmwareLabel(board);
        fwOnBoard.setText(getString(R.string.fw_on_board, onBoard));

        boolean running = fw == Job.RUNNING;
        fwProgress.setVisibility(running || fw == Job.DONE ? View.VISIBLE : View.GONE);
        fwProgress.setIndeterminate(running && (fwPercent < 0 || fwPhase == EspFlasher.Phase.BOOTLOADER
                || fwPhase == EspFlasher.Phase.CONNECTING || fwPhase == EspFlasher.Phase.BAUD));
        fwProgress.setProgress(fw == Job.DONE ? 1000 : Math.max(0, fwPercent) * 10);

        String status = null;
        int colour = R.color.text;
        if (running) {
            status = phaseText();
        } else if (fw == Job.DONE) {
            status = getString(R.string.fw_done) + (fwMessage != null ? "  " + fwMessage : "");
            colour = R.color.green_bright;
        } else if (fw == Job.FAILED) {
            status = fwMessage;
            colour = R.color.red_text;
        } else if (bundle != null && boardRunsLivemap() && isBuildId(board.build) && isBuildId(bundle.build)
                && board.build.compareTo(bundle.build) > 0) {
            status = getString(R.string.fw_board_newer);
            colour = R.color.amber;
        } else if (bundle != null && !connected()) {
            status = getString(R.string.fw_needs_connection);
            colour = R.color.text_muted;
        }
        fwStatus.setText(status);
        fwStatus.setTextColor(getColor(colour));
        fwStatus.setVisibility(status != null ? View.VISIBLE : View.GONE);
        fwTipView.setText(fwTip);
        fwTipView.setVisibility(fwTip != null && fw == Job.FAILED ? View.VISIBLE : View.GONE);

        int text;
        boolean enabled = bundle != null && connected() && !busy, primary = true;
        if (running) {
            text = R.string.fw_installing;
            enabled = false;
        } else if (fw == Job.FAILED) {
            text = R.string.retry;
        } else if (firmwareOk() && bundle != null) {
            text = R.string.fw_current;
            enabled = false;
        } else if (connected() && board != null && LIVEMAP.equals(board.fw)) {
            text = R.string.fw_update;
        } else {
            text = R.string.fw_install;
        }
        if (!enabled) primary = false;
        fwButton.setText(text);
        fwButton.setEnabled(enabled);
        Ui.primary(fwButton, primary || running);
    }

    /** "20261020-131500" (the form tools/fw.sh stamps), which sorts by time. */
    private static boolean isBuildId(String b) {
        return b != null && b.matches("\\d{8}-\\d{6}");
    }

    private void renderWifi() {
        if (destroyed || ssidField == null) return;
        boolean can = boardRunsLivemap() && !busy;
        scan.setEnabled(can);
        usePhone.setVisibility(checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED
                || ssidField.getText().length() == 0 ? View.VISIBLE : View.GONE);
        wifiConnect.setEnabled(can && ssidField.getText().toString().trim().length() > 0);
        wifiConnect.setText(wifi == Job.RUNNING ? R.string.connecting : R.string.wifi_connect);
        Ui.primary(wifiConnect, !wifiOk() || wifi == Job.FAILED);

        String status, detail = null;
        int dot;
        if (wifi == Job.RUNNING) {
            status = wifiMessage;
            dot = R.color.accent;
        } else if (wifi == Job.FAILED) {
            status = wifiMessage;
            dot = R.color.red;
        } else if (!boardRunsLivemap()) {
            status = connected() ? getString(R.string.wifi_needs_fw) : getString(R.string.fw_needs_connection);
            dot = R.color.text_dim;
        } else if (board.ethernet() && !Boolean.FALSE.equals(board.reachable)) {
            status = getString(R.string.wifi_eth_ok, board.ip);
            detail = getString(R.string.wifi_eth_detail);
            dot = R.color.green_bright;
        } else if (board.wifiConnected() && Boolean.FALSE.equals(board.reachable)) {
            // On a WiFi, but not one the phone can talk to (e.g. the firmware's built-in fallback network).
            status = getString(R.string.wifi_unreachable, board.ssid, board.ip);
            dot = R.color.red;
        } else if (board.wifiConnected()) {
            status = getString(R.string.wifi_ok, board.ssid, board.ip);
            detail = signalText(board.rssi) + (wifi == Job.DONE ? "\n" + getString(R.string.wifi_saved_host, board.ip) : "");
            dot = SignalView.qualityColour(board.rssi);
        } else {
            status = getString(R.string.board_wifi_off);
            dot = R.color.text_dim;
        }
        wifiStatus.setText(status);
        wifiDot.setBackgroundTintList(ColorStateList.valueOf(getColor(dot)));
        wifiStatusRow.setVisibility(status != null ? View.VISIBLE : View.GONE);
        wifiDetail.setText(detail);
        wifiDetail.setVisibility(detail != null ? View.VISIBLE : View.GONE);
        if (scanning) scanStatus.setVisibility(View.VISIBLE);
    }

    private void renderChains() {
        boolean domraem = board != null && board.domraem();
        settingBoard = true;
        boardPick.check(domraem ? R.id.boardDomraem : R.id.boardDevkit);
        settingBoard = false;
        for (int i = 0; i < boardPick.getChildCount(); i++) boardPick.getChildAt(i).setEnabled(boardRunsLivemap() && !busy);
        String bmsg = boardJob == Job.RUNNING || boardJob == Job.FAILED ? boardMessage
                : connected() && !boardRunsLivemap() ? getString(R.string.board_needs_fw) : null;
        boardStatus.setText(bmsg);
        boardStatus.setTextColor(getColor(boardJob == Job.FAILED ? R.color.red_text : R.color.text_muted));
        boardStatus.setVisibility(bmsg != null ? View.VISIBLE : View.GONE);
        pinout.setVisibility(domraem ? View.GONE : View.VISIBLE);
        wiringDomraem.setVisibility(domraem ? View.VISIBLE : View.GONE);
        boolean can = boardRunsLivemap() && !busy && editor.valid();
        chainsSave.setEnabled(can);
        chainsSave.setText(chainsJob == Job.RUNNING ? R.string.chains_saving : R.string.chains_save);
        Ui.primary(chainsSave, !chainsOk());
        String msg = chainsMessage;
        int colour = R.color.text_muted;
        if (chainsJob == Job.FAILED) colour = R.color.red_text;
        else if (chainsJob == Job.DONE) colour = R.color.green_bright;
        if (msg == null) {
            if (!editor.valid()) {
                msg = getString(R.string.chains_fix_first);
                colour = R.color.amber;
            } else if (!boardRunsLivemap()) {
                msg = connected() ? getString(R.string.wifi_needs_fw) : getString(R.string.fw_needs_connection);
            } else if (chainsOk()) {
                msg = getString(R.string.chains_saved);
                colour = R.color.green_bright;
            }
        }
        chainsStatus.setText(msg);
        chainsStatus.setTextColor(getColor(colour));
        chainsStatus.setVisibility(msg != null ? View.VISIBLE : View.GONE);
    }

    private void renderDone(boolean allDone) {
        doneHeadline.setText(allDone ? R.string.done_ready : R.string.done_not_ready);
        doneHeadline.setTextColor(getColor(allDone ? R.color.green_bright : R.color.text));
        List<String> lines = new ArrayList<>();
        lines.add(getString(R.string.done_fw, connected() && board != null ? firmwareLabel(board) : getString(R.string.fw_unknown)));
        lines.add(getString(R.string.done_wifi, wifiOk()
                ? board.ethernet() ? getString(R.string.board_eth_on, board.ip)
                : getString(R.string.wifi_value, board.ssid, board.ip, NetFinder.dbm(board.rssi))
                : getString(R.string.board_wifi_off_short)));
        lines.add(getString(R.string.done_address, s.host));
        lines.add(getString(R.string.done_chains, chainsLabel(s.pins, s.counts)));
        doneSummary.setText(String.join("\n", lines));
    }

    /** Thread.sleep for the worker, without the checked exception. */
    private static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
