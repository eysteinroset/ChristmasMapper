package no.mappedchristmas.mapper;

import android.Manifest;
import android.annotation.SuppressLint;
import android.animation.ObjectAnimator;
import android.animation.ValueAnimator;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.content.res.ColorStateList;
import android.graphics.SurfaceTexture;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraMetadata;
import android.media.Image;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.ImageView;
import android.widget.ProgressBar;
import android.widget.TextView;
import android.widget.Toast;
import android.window.OnBackInvokedDispatcher;

import org.json.JSONException;
import org.json.JSONObject;

import no.mappedchristmas.mapper.esp.Discovery;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.List;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * The live mapping screen. On entry: open the camera, "Point the camera at the tree", auto-calibrate
 * (AutoCalibrator), hand the colour model to the engine and start it; from then on the engine
 * drives everything: it gets every frame's spots plus the gyro and rotation sensors, and its
 * commands go to the ESP32 and its phrases to the voice. The whole session is recorded
 * (live-*.rec) for replay on the PC.
 * Threads: camera (detector + engine.frame + recording), sensors, UDP queue, a 15 Hz tick that
 * pulls one snapshot for all three views and the counter, and the UI thread.
 */
public class MapActivity extends Activity implements Cam2.Listener, AutoCalibrator.Host, Udp.Listener {
    private static final String TAG = "MapActivity";
    private static final long TICK_MS = 66;   // ~15 Hz

    // Set up in onCreate.
    private Settings settings;
    private int nLeds;
    private String configJson;
    private LiveEngine engine;
    private LiveSnapshot snap;
    private Cam2 camera;
    private Udp udp;
    private Voice voice;
    private final Recorder recorder = new Recorder();
    private File recFile;   // the recording of this run
    private final Handler main = new Handler(Looper.getMainLooper());
    private HandlerThread tickThread, sensorThread;
    private Handler tick, sensorHandler;
    private SensorManager sensors;

    // Session state.
    private volatile AutoCalibrator calibrator;
    private AutoCalibrator.Result calibration;
    private volatile boolean feeding;        // camera frames go to the engine
    private volatile boolean started;        // engine.start() has been called
    private volatile boolean finishing;      // Done pressed, or the engine finished by itself
    private volatile boolean stopping;       // leaving without a map
    private volatile boolean noContact;
    private volatile int threshold = 24;
    private volatile boolean tickRunning;
    private boolean resumed, cameraOpened, greeted, everPose;
    private boolean udpClosed;               // guarded by this
    private SurfaceTexture openedTexture;
    private long enteredAtMs;
    private AlertDialog dialog;

    // Camera-thread statistics (for the debug overlay).
    private volatile float cameraFps, detectMs, engineMs;
    private volatile int spotCount;
    private long lastFrameNs;

    // Tick -> UI.
    private final Object uiLock = new Object();
    private final int[] uiInts = new int[LiveNative.N_INTS];
    private final double[] uiD = new double[LiveNative.N_DOUBLES];
    private String uiStatus = "";
    private final AtomicBoolean uiPosted = new AtomicBoolean();
    private final int[] shownInts = new int[LiveNative.N_INTS];
    private final double[] shownD = new double[LiveNative.N_DOUBLES];
    private int shownPhase = -1, shownPlaced = -1, shownTotal = -1, shownAz = -1, shownRemaining = -1;

    // Views.
    private CameraView cameraView;
    private PerspectiveView perspective;
    private TopView topView;
    private TextView count, total, phase, status, debug, coverage, perspectiveHint, hunt;
    private String shownHunt = "";
    private View phaseDot, busy;
    private ImageView statusIcon;
    private ProgressBar progressBar;
    private Button stopButton, doneButton;
    private ObjectAnimator pulse;

    private final float[] quat = new float[4];

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        setContentView(R.layout.activity_map);
        bindViews();

        CodePlan plan;
        try {
            plan = CodePlan.load(this);
            settings = Settings.load(this, plan);
            camera = new Cam2(this, this);
            if (camera.timestampSource != CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME)
                Log.w(TAG, "camera timestamps are NOT on the sensor clock: frame and gyro times will not line up");
            nLeds = plan.usable(settings.counts);
            double focal = camera.focalPx > 100 ? camera.focalPx : 1300;
            configJson = plan.engineConfig(settings.counts, settings.spacingCm / 100.0, settings.walkMode,
                    settings.curtain, focal, Cam2.WIDTH, Cam2.HEIGHT);
            engine = new LiveEngine(configJson);
        } catch (Exception e) {
            Log.e(TAG, "setup", e);
            Toast.makeText(this, getString(R.string.engine_failed, String.valueOf(e.getMessage())), Toast.LENGTH_LONG).show();
            finish();
            return;
        }
        snap = new LiveSnapshot(nLeds);
        udp = new Udp(settings.host, this);
        voice = new Voice(this, (p, text) -> showStatus(text, false));
        sensors = (SensorManager) getSystemService(SENSOR_SERVICE);

        tickThread = new HandlerThread("tick");
        tickThread.start();
        tick = new Handler(tickThread.getLooper());
        sensorThread = new HandlerThread("sensors");
        sensorThread.start();
        sensorHandler = new Handler(sensorThread.getLooper());

        cameraView.setListener(t -> main.post(this::openCameraIfReady));
        total.setText(getString(R.string.counter_total, nLeds));
        count.setText(String.valueOf(0));
        progressBar.setMax(Math.max(1, nLeds));
        coverage.setText(getString(R.string.coverage, 0));

        if (Build.VERSION.SDK_INT >= 33)
            getOnBackInvokedDispatcher().registerOnBackInvokedCallback(OnBackInvokedDispatcher.PRIORITY_DEFAULT,
                    this::onBack);
    }

    private void bindViews() {
        cameraView = findViewById(R.id.camera);
        perspective = findViewById(R.id.perspective);
        topView = findViewById(R.id.top);
        count = findViewById(R.id.count);
        total = findViewById(R.id.total);
        phase = findViewById(R.id.phase);
        phaseDot = findViewById(R.id.phaseDot);
        status = findViewById(R.id.status);
        statusIcon = findViewById(R.id.statusIcon);
        debug = findViewById(R.id.debug);
        coverage = findViewById(R.id.coverage);
        hunt = findViewById(R.id.hunt);
        perspectiveHint = findViewById(R.id.perspectiveHint);
        progressBar = findViewById(R.id.progress);
        busy = findViewById(R.id.busy);
        stopButton = findViewById(R.id.stop);
        doneButton = findViewById(R.id.done);

        View topBar = findViewById(R.id.topBar), buttonBar = findViewById(R.id.buttonBar);
        int pad = Ui.dp(this, 8), padB = Ui.dp(this, 16);
        findViewById(R.id.root).setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            topBar.setPadding(in[0] + pad, in[1] + Ui.dp(this, 8), in[2] + pad, 0);
            buttonBar.setPadding(in[0] + padB, Ui.dp(this, 10), in[2] + padB, in[3] + Ui.dp(this, 12));
            return insets;
        });

        cameraView.setOnClickListener(v -> debug.setVisibility(debug.getVisibility() == View.VISIBLE ? View.GONE : View.VISIBLE));
        stopButton.setOnClickListener(v -> onBack());
        doneButton.setOnClickListener(v -> finishMapping(false));

        pulse = ObjectAnimator.ofFloat(phaseDot, View.ALPHA, 1f, 0.3f);
        pulse.setDuration(900);
        pulse.setRepeatMode(ValueAnimator.REVERSE);
        pulse.setRepeatCount(ValueAnimator.INFINITE);
        pulse.start();
    }

    // ---- lifecycle

    @Override
    protected void onResume() {
        super.onResume();
        if (engine == null) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, 1);
            return;
        }
        resumed = true;
        cameraView.onResume();
        perspective.onResume();
        topView.onResume();
        Sensor gyro = sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        Sensor rot = sensors.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (gyro != null) sensors.registerListener(sensorListener, gyro, SensorManager.SENSOR_DELAY_GAME, sensorHandler);
        if (rot != null) sensors.registerListener(sensorListener, rot, SensorManager.SENSOR_DELAY_GAME, sensorHandler);
        tickRunning = true;
        tick.removeCallbacks(tickRun);
        tick.post(tickRun);
        if (!greeted) {
            greeted = true;
            enteredAtMs = SystemClock.uptimeMillis();
            voice.say(Voice.POINT_AT_TREE);
        }
        openCameraIfReady();
    }

    @Override
    protected void onPause() {
        super.onPause();
        if (engine == null || !resumed) return;
        resumed = false;
        AutoCalibrator cal = calibrator;
        if (cal != null) {   // calibrate again from the start when we are back
            calibrator = null;
            cal.cancel();
        }
        tickRunning = false;
        tick.removeCallbacks(tickRun);
        sensors.unregisterListener(sensorListener);
        if (cameraOpened) {
            camera.close();
            cameraOpened = false;
            openedTexture = null;
        }
        cameraView.onPause();
        perspective.onPause();
        topView.onPause();
        if (!finishing) voice.stop();   // let "Done!" play on into the viewer
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        if (pulse != null) pulse.cancel();
        if (engine == null) return;
        feeding = false;
        if (!finishing) stopping = true;
        AutoCalibrator cal = calibrator;
        if (cal != null) cal.cancel();
        if (dialog != null) dialog.dismiss();
        if (!finishing) lightsOffAndCloseUdp();   // leave the tree dark (Done does this itself)
        recorder.stop();
        voice.releaseWhenIdle();
        tickThread.quitSafely();
        sensorThread.quitSafely();
        LiveEngine e = engine;
        new Thread(e::destroy, "engine-destroy").start();   // waits for running calls, maybe finish()
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        super.onRequestPermissionsResult(code, perms, results);
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            Toast.makeText(this, R.string.camera_permission, Toast.LENGTH_LONG).show();
            finish();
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
        if (finishing) return;
        if (!started) {
            leave();
            return;
        }
        if (dialog != null && dialog.isShowing()) return;
        dialog = new AlertDialog.Builder(this)
                .setTitle(R.string.stop_title)
                .setMessage(R.string.stop_message)
                .setNegativeButton(R.string.keep_going, null)
                .setPositiveButton(R.string.stop_confirm, (d, w) -> leave())
                .show();
    }

    /** Stop: no map; LEDs off; back to the setup screen. The recording is kept. */
    private void leave() {
        if (finishing) return;
        stopping = true;
        feeding = false;
        AutoCalibrator cal = calibrator;
        if (cal != null) cal.cancel();
        lightsOffAndCloseUdp();
        recorder.stop();
        finish();
    }

    /** Drops what the engine still wanted to send, turns the LEDs off and lets the queue run dry. Once. */
    private synchronized void lightsOffAndCloseUdp() {
        if (udpClosed) return;
        udpClosed = true;
        udp.clear();
        udp.send("0");
        udp.shutdown();
    }

    // ---- camera

    private void openCameraIfReady() {
        SurfaceTexture st = cameraView.texture();
        if (!resumed || st == null || stopping || finishing) return;
        if (cameraOpened && st == openedTexture) return;
        if (cameraOpened) camera.close();   // the GL context was recreated: open on the new texture
        cameraOpened = true;
        openedTexture = st;
        camera.open(st);
        if (calibration != null) {   // back after a pause: same settings, focus again
            camera.setExposure(calibration.exposureNs, calibration.iso);
            camera.focusOnce();
            if (camera.awbLocked()) {
                // A new session starts its white balance afresh: let it settle on the blinking tree
                // (which averages to white, like the calibration's white) before freezing it again.
                camera.setAwbLock(false);
                main.postDelayed(() -> {
                    if (resumed && cameraOpened) camera.setAwbLock(true);
                }, 1500);
            }
        } else {
            startCalibration();
        }
    }

    @Override
    public void onImage(Image img) {   // camera thread
        long ts = img.getTimestamp();
        if (lastFrameNs != 0 && ts > lastFrameNs) cameraFps = 0.9f * cameraFps + 0.1f * (1e9f / (ts - lastFrameNs));
        lastFrameNs = ts;
        AutoCalibrator cal = calibrator;
        if (cal != null) {
            cal.onImage(img);
            return;
        }
        if (!feeding) return;
        long t0 = System.nanoTime();
        Image.Plane[] p = img.getPlanes();
        float[] spots = Detector.detect(p[0].getBuffer(), img.getWidth(), img.getHeight(), p[0].getRowStride(),
                p[1].getBuffer(), p[2].getBuffer(), p[2].getRowStride(), p[2].getPixelStride(), threshold);
        long t1 = System.nanoTime();
        int n = spots.length / Detector.STRIDE;
        long exposure = camera.actualExposureNs;
        recorder.frame(ts, exposure, camera.actualIso, spots, n);
        engine.frame(ts, exposure, spots, n);
        long t2 = System.nanoTime();
        detectMs = 0.9f * detectMs + 0.1f * (t1 - t0) / 1e6f;
        engineMs = 0.9f * engineMs + 0.1f * (t2 - t1) / 1e6f;
        spotCount = n;
    }

    private final SensorEventListener sensorListener = new SensorEventListener() {
        @Override
        public void onSensorChanged(SensorEvent e) {   // sensor thread
            int type = e.sensor.getType();
            if (type == Sensor.TYPE_GYROSCOPE) {
                engine.gyro(e.timestamp, e.values[0], e.values[1], e.values[2]);
                recorder.gyro(e.timestamp, e.values[0], e.values[1], e.values[2]);
            } else if (type == Sensor.TYPE_GAME_ROTATION_VECTOR) {
                SensorManager.getQuaternionFromVector(quat, e.values);   // w x y z
                engine.rotation(e.timestamp, quat[0], quat[1], quat[2], quat[3]);
                recorder.rotation(e.timestamp, quat[0], quat[1], quat[2], quat[3]);
            }
        }

        @Override
        public void onAccuracyChanged(Sensor sensor, int accuracy) {}
    };

    // ---- calibration (AutoCalibrator.Host; called on the calibration thread)

    private void startCalibration() {
        if (calibration != null || calibrator != null || stopping || finishing) return;
        AutoCalibrator cal = new AutoCalibrator(this, camera, nLeds, enteredAtMs);
        calibrator = cal;
        new Thread(cal, "calibrate").start();
    }

    @Override
    public String send(String cmd) {
        return Udp.sendSync(settings.host, cmd, Udp.TRIES);
    }

    @Override
    public void progress(int textRes) {
        main.post(() -> {
            if (calibration == null) showStatus(getString(textRes), false);
        });
    }

    @Override
    public void say(int phrase) {
        voice.say(phrase);
    }

    @Override
    public void calibrated(AutoCalibrator cal, AutoCalibrator.Result r) {
        main.post(() -> onCalibrated(cal, r));
    }

    @Override
    public void failed(AutoCalibrator cal, int reason) {
        main.post(() -> onCalibrationFailed(cal, reason));
    }

    private void onCalibrated(AutoCalibrator cal, AutoCalibrator.Result r) {
        if (cal != calibrator) return;   // an older run, cancelled when the activity paused
        calibrator = null;
        if (stopping || finishing || isFinishing()) return;
        calibration = r;
        threshold = r.threshold;
        saveCalibration(r);
        engine.setColourModel(r.model);
        startRecording(r);
        // The calibration already set the LED level; tell the engine (and the recording) as if it had
        // sent it, so start() keeps this level instead of its default V2.
        long now = SystemClock.elapsedRealtimeNanos();
        String level = "V" + r.level, reply = "Level " + r.level;
        engine.commandDone(now, level, reply);
        recorder.text(now, level + " -> " + reply);
        feeding = true;
        started = true;
        engine.start();
        doneButton.setEnabled(true);
        showStatus(getString(R.string.cal_done, r.millis / 1000.0, r.accuracy), false);
    }

    private void onCalibrationFailed(AutoCalibrator cal, int reason) {
        if (cal != calibrator) return;
        calibrator = null;
        if (reason == AutoCalibrator.FAIL_CANCELLED || stopping || finishing || isFinishing() || !resumed) return;
        if (reason == AutoCalibrator.FAIL_NO_CONTACT) {
            // The saved address may be an old one: look for the controller before bothering the user.
            showStatus(getString(R.string.finding), false);
            new Thread(() -> {
                List<Discovery.Found> found = Discovery.run(this, 2500, 4000);
                main.post(() -> {
                    if (stopping || finishing || isFinishing() || !resumed) return;
                    String ip = found.size() == 1 ? found.get(0).ip : null;
                    if (ip == null || ip.equals(settings.host)) {
                        showCalibrationFailure(reason);
                        return;
                    }
                    Log.i(TAG, "controller moved: " + settings.host + " -> " + ip);
                    settings.host = ip;
                    settings.save(this);
                    udp.close();
                    udp = new Udp(ip, this);
                    startCalibration();
                });
            }, "discovery").start();
            return;
        }
        showCalibrationFailure(reason);
    }

    private void showCalibrationFailure(int reason) {
        int title;
        String message;
        if (reason == AutoCalibrator.FAIL_NO_CONTACT) {
            voice.say(Voice.NO_CONTACT);
            title = R.string.no_contact_title;
            message = getString(R.string.no_contact_message, settings.host);
        } else if (reason == AutoCalibrator.FAIL_NO_LIGHTS) {
            title = R.string.no_lights_title;
            message = getString(R.string.no_lights_message);
        } else {
            title = R.string.camera_failed_title;
            message = getString(R.string.camera_failed_message);
        }
        showStatus(getString(title), true);
        dialog = new AlertDialog.Builder(this)
                .setTitle(title)
                .setMessage(message)
                .setCancelable(false)
                .setNegativeButton(R.string.back, (d, w) -> leave())
                .setPositiveButton(R.string.retry, (d, w) -> {
                    showStatus("", false);
                    if (reason == AutoCalibrator.FAIL_CAMERA && cameraOpened) {   // reopen, then calibrate
                        camera.close();
                        cameraOpened = false;
                        openedTexture = null;
                        openCameraIfReady();
                    } else {
                        startCalibration();
                    }
                })
                .show();
    }

    private void saveCalibration(AutoCalibrator.Result r) {
        StringBuilder model = new StringBuilder();
        for (double v : r.model) model.append(model.length() > 0 ? "," : "").append((float) v);
        SharedPreferences.Editor e = getSharedPreferences("calibration", MODE_PRIVATE).edit();
        e.putLong("exposureNs", r.exposureNs).putInt("iso", r.iso).putInt("level", r.level)
                .putInt("threshold", r.threshold).putInt("accuracy", r.accuracy).putString("awb", r.awb)
                .putString("colour_model", model.toString()).putLong("time", System.currentTimeMillis()).apply();
    }

    private void startRecording(AutoCalibrator.Result r) {
        String name = "live-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()) + ".rec";
        try {
            JSONObject h = new JSONObject();
            h.put("app", "mapper3");
            h.put("round", "live");
            h.put("width", Cam2.WIDTH);
            h.put("height", Cam2.HEIGHT);
            h.put("focal", camera.focalPx);
            h.put("hz", CodePlan.CODE_HZ);
            h.put("level", r.level);
            h.put("threshold", r.threshold);
            h.put("exposure_ns", r.exposureNs);
            h.put("iso", r.iso);
            h.put("ts_source", camera.timestampSource);
            h.put("host", settings.host);
            h.put("chains", settings.chainsText());
            h.put("calibration", r.toJson());
            h.put("config", new JSONObject(configJson));
            recFile = new File(filesDir(), name);
            recorder.start(recFile, h.toString());
        } catch (IOException | JSONException e) {
            Log.e(TAG, "recording not started", e);
        }
    }

    // ---- the ESP32 (Udp.Listener; called on the UDP thread)

    @Override
    public void done(long tNs, String cmd, String reply) {
        engine.commandDone(tNs, cmd, reply);
        recorder.text(tNs, cmd + " -> " + reply);
        if (noContact) {
            noContact = false;
            main.post(() -> showStatus("", false));
        }
    }

    @Override
    public void failed(String cmd, int failuresInARow) {
        engine.commandFailed(cmd);
        recorder.text(SystemClock.elapsedRealtimeNanos(), cmd + " -> null");
        if (failuresInARow >= 2 && !stopping && !finishing) {
            noContact = true;
            voice.say(Voice.NO_CONTACT);
            main.post(() -> showStatus(getString(R.string.no_contact_banner), true));
        }
    }

    // ---- the 15 Hz tick: one snapshot for everything

    private final Runnable tickRun = new Runnable() {
        @Override
        public void run() {
            if (!tickRunning) return;
            tick();
            tick.postDelayed(this, TICK_MS);
        }
    };

    private void tick() {
        if (!engine.snapshot(snap)) return;
        if (started && !stopping) for (String c : engine.takeCommands()) udp.send(c);
        for (int p : engine.takePhrases()) voice.say(p);
        if (feeding) cameraView.setSnapshot(snap);
        else cameraView.clearTracks();
        perspective.update(snap);
        topView.update(snap);
        synchronized (uiLock) {
            System.arraycopy(snap.ints, 0, uiInts, 0, uiInts.length);
            System.arraycopy(snap.d, 0, uiD, 0, uiD.length);
            uiStatus = snap.status;
        }
        if (uiPosted.compareAndSet(false, true)) main.post(uiUpdate);
        if (snap.phase() == LiveNative.PHASE_FINISHED && started && !finishing && !stopping)
            main.post(() -> finishMapping(true));
    }

    private final Runnable uiUpdate = this::updateUi;

    private void updateUi() {
        uiPosted.set(false);
        String st;
        synchronized (uiLock) {
            System.arraycopy(uiInts, 0, shownInts, 0, shownInts.length);
            System.arraycopy(uiD, 0, shownD, 0, shownD.length);
            st = uiStatus;
        }
        int[] in = shownInts;
        int ph = started ? in[LiveNative.I_PHASE] : -1;
        if (ph != shownPhase) {
            shownPhase = ph;
            int label, colour;
            switch (ph) {
                case LiveNative.PHASE_MAPPING: label = R.string.phase_mapping; colour = R.color.green_bright; break;
                case LiveNative.PHASE_STUBBORN: label = R.string.phase_stubborn; colour = R.color.amber; break;
                case LiveNative.PHASE_FINISHED: label = R.string.phase_done; colour = R.color.green_bright; break;
                case LiveNative.PHASE_IDLE:
                case LiveNative.PHASE_BOOTSTRAP: label = R.string.phase_starting; colour = R.color.accent; break;
                default: label = R.string.phase_calibrating; colour = R.color.accent; break;
            }
            phase.setText(label);
            phaseDot.setBackgroundTintList(ColorStateList.valueOf(getColor(colour)));
            if (ph == LiveNative.PHASE_FINISHED) {
                pulse.cancel();
                phaseDot.setAlpha(1f);
            }
        }
        int placed = in[LiveNative.I_MAPPED] + in[LiveNative.I_APPROX]
                + (in[LiveNative.I_PHASE] == LiveNative.PHASE_FINISHED ? in[LiveNative.I_INTERP] : 0);
        int tot = in[LiveNative.I_TOTAL] > 0 ? in[LiveNative.I_TOTAL] : nLeds;
        if (ph == LiveNative.PHASE_STUBBORN && tot - placed != shownRemaining) {
            // The last ones: say how many, so the change of mode is unmistakable.
            shownRemaining = tot - placed;
            phase.setText(getString(R.string.phase_stubborn_n, shownRemaining));
        }
        if (tot != shownTotal) {
            shownTotal = tot;
            total.setText(getString(R.string.counter_total, tot));
            progressBar.setMax(Math.max(1, tot));
        }
        if (placed != shownPlaced) {
            shownPlaced = placed;
            count.setText(String.valueOf(placed));
            progressBar.setProgress(placed);
        }
        int az = (int) Math.round(Math.max(0, Math.min(360, shownD[LiveNative.D_AZ_COVERED])));
        if (az != shownAz) {
            shownAz = az;
            coverage.setText(getString(R.string.coverage, az));
        }
        // What is left and what the hunt is doing: one short line under the top view.
        String h = "";
        int huntN = (int) shownD[LiveNative.D_HUNT + LiveNative.H_N];
        if (ph == LiveNative.PHASE_MAPPING || ph == LiveNative.PHASE_STUBBORN) {
            if (shownD[LiveNative.D_HUNT + LiveNative.H_ACTIVE] != 0 && huntN > 0) h = getString(R.string.hunt_now, huntN);
            else if (in[LiveNative.I_N_REGIONS] > 0 && tot - placed > 0) h = getString(R.string.hunt_left, tot - placed);
            if (in[LiveNative.I_GLIMPSE] > 0) h += (h.isEmpty() ? "" : "\n") + getString(R.string.hunt_glimpsed, in[LiveNative.I_GLIMPSE]);
        }
        if (!h.equals(shownHunt)) {
            shownHunt = h;
            hunt.setText(h);
            hunt.setVisibility(h.isEmpty() ? View.GONE : View.VISIBLE);
        }
        boolean pose = in[LiveNative.I_POSE_VALID] != 0;
        everPose |= pose;
        if (pose && in[LiveNative.I_DEAD_RECKONED] != 0) {
            perspectiveHint.setText(R.string.pose_coasting);
            perspectiveHint.setVisibility(View.VISIBLE);
        } else if (pose) {
            perspectiveHint.setVisibility(View.GONE);
        } else {
            perspectiveHint.setText(everPose ? R.string.pose_lost : R.string.map_empty);
            perspectiveHint.setVisibility(View.VISIBLE);
        }
        if (debug.getVisibility() == View.VISIBLE) debug.setText(debugText(st));
    }

    private String debugText(String engineStatus) {
        int[] in = shownInts;
        double[] d = shownD;
        long exp = camera.actualExposureNs;
        return String.format(Locale.US,
                "camera %4.1f fps   engine %4.1f fps %5.1f ms\n"
                        + "detector %4.1f ms   engine call %4.1f ms\n"
                        + "spots %d   tracks %d   lit %d\n"
                        + "1/%d s   ISO %d   threshold %d   level %d\n"
                        + "mapped %d + %d approx. + %d est.   seen %d   blob %d\n"
                        + "f %.0f px   k1 %.3f   tree %.2f × %.2f   %s\n%s",
                cameraFps, d[LiveNative.D_FPS], d[LiveNative.D_MS], detectMs, engineMs,
                spotCount, in[LiveNative.I_TRACKS], in[LiveNative.I_LIT],
                exp > 0 ? Math.round(1e9 / exp) : 0, camera.actualIso, threshold,
                calibration != null ? calibration.level : 0,
                in[LiveNative.I_MAPPED], in[LiveNative.I_APPROX], in[LiveNative.I_INTERP], in[LiveNative.I_SEEN],
                in[LiveNative.I_MERGED], d[LiveNative.D_FOCAL], d[LiveNative.D_K1], d[LiveNative.D_TREE_HEIGHT],
                d[LiveNative.D_TREE_RADIUS], in[LiveNative.I_SCALE_KNOWN] != 0 ? "m" : "(no scale)", engineStatus);
    }

    /** The status line: the last spoken phrase, a calibration step, or (red) a problem. */
    private void showStatus(String text, boolean error) {
        status.setText(text);
        status.setTextColor(getColor(error ? R.color.red_text : R.color.text));
        statusIcon.setImageTintList(ColorStateList.valueOf(getColor(error ? R.color.red_text : R.color.accent)));
        statusIcon.setVisibility(text.isEmpty() ? View.INVISIBLE : View.VISIBLE);
    }

    // ---- finishing

    /** Done: global adjustment, export, save map3d.json, show it. engineDone = the engine already finished. */
    private void finishMapping(boolean engineDone) {
        if (!started || finishing || stopping) return;
        finishing = true;
        feeding = false;
        stopButton.setEnabled(false);
        doneButton.setEnabled(false);
        busy.setAlpha(0f);
        busy.setVisibility(View.VISIBLE);
        busy.animate().alpha(1f).setDuration(250).start();
        LiveEngine e = engine;
        new Thread(() -> {
            if (!engineDone) e.finish();   // an engine error is logged; the export below still runs
            for (int p : e.takePhrases()) voice.say(p);
            String error = null;
            try {
                saveMap(e.exportJson());
            } catch (IOException | RuntimeException ex) {
                Log.e(TAG, "save map", ex);
                error = String.valueOf(ex.getMessage());
            }
            lightsOffAndCloseUdp();
            recorder.stop();
            String err = error;
            main.post(() -> afterFinish(err));
        }, "finish").start();
    }

    private void afterFinish(String error) {
        if (isDestroyed()) return;
        if (error != null) {
            busy.setVisibility(View.GONE);
            Toast.makeText(this, getString(R.string.save_failed, error), Toast.LENGTH_LONG).show();
            finish();
            return;
        }
        startActivity(new Intent(this, ViewerActivity.class));
        finish();
    }

    /** Atomic: written next to the map, then renamed over it. */
    private void saveMap(String json) throws IOException {
        if (json == null || json.isEmpty()) throw new IOException("empty map");
        File dst = LedMap.file(this), tmp = new File(dst.getParentFile(), dst.getName() + ".part");
        try (FileOutputStream out = new FileOutputStream(tmp)) {
            out.write(json.getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
        if (!tmp.renameTo(dst)) throw new IOException("could not replace " + dst);
    }

    private File filesDir() {
        File d = getExternalFilesDir(null);
        return d != null ? d : getFilesDir();
    }
}
