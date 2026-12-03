package ra.scan3d.probe;

import android.Manifest;
import android.app.Activity;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureFailure;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.database.Cursor;
import android.provider.MediaStore;
import android.util.Range;
import android.util.Size;
import android.view.HapticFeedbackConstants;
import android.view.Surface;
import android.view.TextureView;
import android.view.WindowManager;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Съёмка для сканера: основная камера (0) с закреплёнными яркостью, фокусом и цветом, стабилизатор выключен.
 * Снимок делается сам, когда телефон повернулся на STEP_DEG с прошлого снимка и замер (по гироскопу).
 * Для каждого снимка по гироскопу считается смаз в пикселях — часы камеры и гироскопа общие.
 * Всё складывается в Загрузки/Scan3D/scan_дата_время: снимки, frames.csv, gyro.csv, cameras.txt, scan.txt.
 */
public class CaptureActivity extends Activity implements SensorEventListener {

    // ---- настройки съёмки
    private static final double STEP_DEG = 10;            // поворот телефона между снимками
    private static final long EXP_SHORT_NS = 10_000_000L; // обычно выдержка не длиннее 1/100 с — меньше смаза
    private static final long EXP_LONG_NS = 20_000_000L;  // в полутьме до 1/50 с — приложение дольше ждёт неподвижности
    private static final int ISO_SOFT = 1600;             // до этой чувствительности шум терпимый
    private static final int ISO_MAX = 3200;              // выше — слишком шумно
    // допустимый смаз на полном снимке 4624 пкс; при расчёте снимки уменьшаются до 1600 — там это ~1,4 пкс
    private static final double BLUR_MAX_PX = 4.0;
    // Снимок-якорь считается по копии в 4 раза меньше: 8 пкс смаза на полном снимке там — 2 пкс, точкам не мешает.
    // Поэтому при живой модели допуск мягче, и снимок получается без полной остановки.
    private static final double BLUR_ANCHOR_PX = 8.0;
    // С 0.18 якоря выключены: модель теперь прикладывается к уже построенному «по лучам» и каждая карта — со своей
    // поправкой, а поправка по снимкам считает только положение камеры, не ошибку самой карты. На проверочной сцене
    // вместе они дают хуже, чем приложение одно (форма 0.37 против 0.30 мм). Код оставлен для следующих опытов.
    private static final boolean ANCHORS = false;
    /**
     * Идёт работа после прошлой съёмки (модель, архивы, уточнение) — новую не начинать: мешали бы друг другу.
     * Общие для приложения: экран могут пересоздать, пока поток записи доделывает прошлую съёмку.
     */
    static volatile boolean afterScan;
    static volatile String busyName = "";      // её рабочую папку уборка остатков не трогает
    static volatile String refiningName = "";  // скан, модель которого сейчас уточняется (для экрана «Сканы»)
    static volatile String workNote = "";      // что сейчас делается после съёмки (строка состояния, «Сканы»)
    static volatile Refine activeRefine;       // идущее уточнение — его можно прервать
    static volatile long workSince;            // с какого момента идёт работа после съёмки (для «м:сс»)
    private long lastBusyTap;                  // «Старт» во время работы после съёмки: второе нажатие за 5 с — прервать
    private volatile String busyHint = "";     // подсказка на 5 с после такого нажатия

    private static boolean watching;
    private static int started;   // сколько экранов приложения сейчас видно

    /** Приложение ушло с экрана / вернулось — в журнал идущего уточнения (видно, не из-за этого ли оно шло долго). */
    private static void watchForeground(android.app.Application app) {
        if (watching) return;
        watching = true;
        app.registerActivityLifecycleCallbacks(new android.app.Application.ActivityLifecycleCallbacks() {
            @Override
            public void onActivityStarted(android.app.Activity a) {
                if (started++ == 0) {
                    Refine r = activeRefine;
                    if (r != null) r.event("приложение снова на экране");
                }
            }

            @Override
            public void onActivityStopped(android.app.Activity a) {
                if (--started == 0) {
                    Refine r = activeRefine;
                    if (r != null) r.event("приложение ушло с экрана");
                }
            }

            @Override
            public void onActivityCreated(android.app.Activity a, Bundle b) {
            }

            @Override
            public void onActivityResumed(android.app.Activity a) {
            }

            @Override
            public void onActivityPaused(android.app.Activity a) {
            }

            @Override
            public void onActivitySaveInstanceState(android.app.Activity a, Bundle b) {
            }

            @Override
            public void onActivityDestroyed(android.app.Activity a) {
            }
        });
    }

    /** Сколько идёт работа после съёмки, « · м:сс» (пусто, если не идёт). */
    static String busyElapsed() {
        long t = workSince;
        if (!afterScan || t == 0) return "";
        long s = (android.os.SystemClock.elapsedRealtime() - t) / 1000;
        return String.format(Locale.US, " · %d:%02d", s / 60, s % 60);
    }
    private static final long STILL_WINDOW_NS = 120_000_000L; // сколько телефон должен быть спокоен перед снимком
    private static final String CAM = "0";
    private static final int REQ_CAMERA = 1;

    // ---- интерфейс
    private AspectTextureView preview;
    private CloudView live3d;          // запасной путь: облако по снимкам (если своя библиотека не загрузилась)
    private LiveRecon live;
    private LiveView liveMesh;         // своя живая модель по видео
    private TrackOverlay overlay;      // точки слежения поверх изображения камеры
    private volatile LiveFusion lf;
    private volatile int meshVer;
    private volatile boolean meshPulling;
    private volatile double[] volShown;
    private final ExecutorService meshPull = Executors.newSingleThreadExecutor();
    private volatile String liveSaved = "";
    private volatile boolean photosOn = false; // снимки для точного расчёта вдобавок к живой модели
    private volatile LiveFusion anchorLf;       // живая модель, которой отдаём положения снимков-якорей
    private volatile boolean anchorsThisScan;   // в этой съёмке снимки служат якорями живой модели
    private Button bStudy;
    private boolean studyOn;
    private volatile String liveNote = "";
    private TextView status;
    private Button bStart, bShot, bTorch;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private volatile boolean resumed;

    // ---- камера
    private HandlerThread camThread, sensThread;
    private Handler camH, sensH;
    private final ExecutorService writer = Executors.newSingleThreadExecutor();
    private CameraManager cm;
    private CameraCharacteristics cc;
    private volatile CameraDevice dev;
    private volatile CameraCaptureSession ss;
    private ImageReader jpeg, yuv;
    private Surface prevSurface;
    private Size jpegSize, prevSize, yuvSize;
    private HandlerThread yuvThread;
    private Handler yuvH;
    private int sensorOrient = 90;
    private double yfx, yfy, ycx, ycy;  // калибровка для видео 640×480
    private volatile long skewNs;
    private double fx = 3356.56, fy = 3356.56, cx = 2312, cy = 1736; // уточняются из характеристик камеры
    private volatile TotalCaptureResult lastPrev;
    private volatile boolean torch;
    private volatile String camError;
    private boolean opening; // только в потоке камеры: открытие уже запрошено

    // ---- съёмка
    private volatile boolean scanning, inFlight;
    private volatile long inFlightSince; // если снимок потерялся — через 3 с разрешаем следующий
    private long lockedExp;
    private int lockedIso;
    private float lockedFocus;
    private boolean dark;
    private String scanPath, scanName;
    // Снимки съёмки сначала ложатся в папку приложения, а в конце — одним архивом photos.zip в Загрузки:
    // отдельные JPEG в Загрузках галерея показывает как фотографии и засоряется ими.
    private volatile File photoDir;
    private volatile int shots, blurred;
    private final StringBuilder framesCsv = new StringBuilder();
    private final StringBuilder gyroCsv = new StringBuilder();
    // акселерометр — для будущего расчёта настоящего размера (метры по ускорениям телефона); в архив для разбора
    private final StringBuilder accelCsv = new StringBuilder();
    private volatile int liveState = -1;     // состояние слежения по последнему опросу
    private long lostSinceMs, lastBuzzMs;    // когда слежение потеряно и когда последний раз дрожали
    private final Map<Long, TotalCaptureResult> pendRes = new HashMap<>();
    private final Map<Long, byte[]> pendImg = new HashMap<>();
    private volatile float[] capQ;

    // ---- датчики (пишутся в потоке датчиков)
    private SensorManager sm;
    private final Object qLock = new Object();
    private final float[] qNow = {1, 0, 0, 0};
    private float[] qLast;
    private final long[] gT = new long[8192];
    private final float[] gW = new float[8192];
    private int gHead, gCount;
    private volatile double angleSinceLast, rateNowDps;
    private volatile boolean waitingStill;

    // ================================================================ жизненный цикл

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        watchForeground(getApplication());
        // значок «обрабатываю съёмку» в шторке (Android 13+): спросить один раз
        if (android.os.Build.VERSION.SDK_INT >= 33
                && checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED   // не вместе с вопросом о камере
                && checkSelfPermission(android.Manifest.permission.POST_NOTIFICATIONS) != android.content.pm.PackageManager.PERMISSION_GRANTED
                && !getSharedPreferences("settings", MODE_PRIVATE).getBoolean("asked_notif", false)) {
            getSharedPreferences("settings", MODE_PRIVATE).edit().putBoolean("asked_notif", true).apply();
            requestPermissions(new String[]{android.Manifest.permission.POST_NOTIFICATIONS}, 77);
        }
        cm = getSystemService(CameraManager.class);
        sm = getSystemService(SensorManager.class);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(6);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            v.setPadding(pad + insets.getSystemWindowInsetLeft(), pad + insets.getSystemWindowInsetTop(),
                    pad + insets.getSystemWindowInsetRight(), pad + insets.getSystemWindowInsetBottom());
            return insets;
        });

        preview = new AspectTextureView(this);
        android.widget.FrameLayout box = new android.widget.FrameLayout(this);
        box.addView(preview, new android.widget.FrameLayout.LayoutParams(
                android.widget.FrameLayout.LayoutParams.MATCH_PARENT, android.widget.FrameLayout.LayoutParams.WRAP_CONTENT));
        overlay = new TrackOverlay(this, preview);
        box.addView(overlay, new android.widget.FrameLayout.LayoutParams(
                android.widget.FrameLayout.LayoutParams.MATCH_PARENT, android.widget.FrameLayout.LayoutParams.MATCH_PARENT));
        int side = (int) (getResources().getDisplayMetrics().widthPixels * 0.5f);
        android.widget.FrameLayout.LayoutParams lp3 = new android.widget.FrameLayout.LayoutParams(
                LiveFusion.available ? side : dp(170), LiveFusion.available ? side : dp(170),
                android.view.Gravity.TOP | android.view.Gravity.END);
        lp3.setMargins(dp(4), dp(4), dp(4), dp(4));
        if (LiveFusion.available) {
            liveMesh = new LiveView(this);
            liveMesh.setZOrderOnTop(true); // окно модели поверх изображения камеры
            box.addView(liveMesh, lp3);
            liveMesh.setVisibility(android.view.View.INVISIBLE);
        } else {
            live3d = new CloudView(this, true);
            live3d.setZOrderOnTop(true);
            box.addView(live3d, lp3);
            live3d.setVisibility(android.view.View.INVISIBLE);
        }
        root.addView(box, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));
        live = new LiveRecon(this, new LiveRecon.Listener() {
            @Override
            public void onCloud(CloudView.Cloud c, int images, long ms) {
                ui.post(() -> {
                    live3d.setVisibility(android.view.View.VISIBLE);
                    live3d.setCloud(c);
                    liveNote = String.format(Locale.US, "живое облако: сошлось %d из %d снимков, точек %d (%.1f с)",
                            c.cams, images, c.n - c.cams, ms / 1000.0);
                });
            }

            @Override
            public void onStatus(String st) {
                liveNote = st;
            }

            @Override
            public void onPoses(int[] ids, double[] r9, double[] c3, double ratio, int images, long ms) {
                LiveFusion f = anchorLf;
                if (f != null && ids.length >= 3) f.setAnchors(ids, r9, c3);
                String fr = "";
                if (ratio > 0) {
                    fr = String.format(Locale.US, " · фокусное по снимкам ×%.3f", ratio);
                    // уточнённое фокусное запоминаем для следующих съёмок — только по достаточному числу снимков
                    if (ids.length >= 8 && ratio > 0.9 && ratio < 1.1) {
                        getSharedPreferences("calib", MODE_PRIVATE).edit().putFloat("focal_ratio", (float) ratio)
                                .putInt("focal_views", ids.length).apply();
                        fr += " (запомнено)";
                    }
                }
                liveNote = String.format(Locale.US, "снимки-якоря: сошлось %d из %d (%.0f с)%s", ids.length, images, ms / 1000.0, fr);
            }
        });

        status = new TextView(this);
        status.setTypeface(Typeface.MONOSPACE);
        status.setTextSize(12);
        status.setPadding(0, dp(4), 0, dp(4));
        // текст в прокрутке: если не влезает, его можно пролистать, а не прячется под кнопками
        android.widget.ScrollView statusScroll = new android.widget.ScrollView(this);
        statusScroll.addView(status);
        root.addView(statusScroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        LinearLayout row = new LinearLayout(this);
        bStart = new Button(this);
        bStart.setText("Старт");
        bShot = new Button(this);
        bShot.setText("Снимок");
        bTorch = new Button(this);
        bTorch.setText("Фонарик");
        Button bScans = new Button(this);
        bScans.setText("Сканы");
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        row.addView(bStart, lp);
        row.addView(bShot, new LinearLayout.LayoutParams(lp));
        row.addView(bTorch, new LinearLayout.LayoutParams(lp));
        row.addView(bScans, new LinearLayout.LayoutParams(lp));
        root.addView(row);
        bScans.setOnClickListener(v -> {
            if (scanning) return;
            startActivity(new Intent(this, ScansActivity.class));
        });
        LinearLayout row2 = new LinearLayout(this);
        Button bProcess = new Button(this);
        bProcess.setText("Расчёт");
        Button bSettings = new Button(this);
        bSettings.setText("Настройки");
        bStudy = new Button(this);
        bStudy.setText("Цвет");
        bStudy.setOnClickListener(v -> {
            studyOn = !studyOn;
            bStudy.setText(studyOn ? "Изучено" : "Цвет");
            if (liveMesh != null) liveMesh.setStudied(studyOn);
        });
        bStudy.setEnabled(LiveFusion.available);
        row2.addView(bProcess, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        row2.addView(bStudy, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        row2.addView(bSettings, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        // всё, что выбирается до съёмки (снимки во время съёмки, уточнение, калибровка, зонд, «О программе»), — там
        bSettings.setOnClickListener(v -> {
            if (scanning) return;
            startActivity(new Intent(this, SettingsActivity.class));
        });
        root.addView(row2);
        bProcess.setOnClickListener(v -> {
            if (scanning) return;
            startActivity(new Intent(this, ProcessActivity.class));
        });
        setContentView(root);

        bStart.setOnClickListener(v -> {
            if (camH == null) return;
            camH.post(scanning ? this::stopScan : this::startScan);
        });
        bShot.setOnClickListener(v -> {
            if (!scanning || inFlight || camH == null) return;
            synchronized (qLock) {
                capQ = qNow.clone();
            }
            inFlight = true;
            inFlightSince = System.nanoTime();
            camH.post(this::shoot);
        });
        bTorch.setOnClickListener(v -> {
            if (scanning || camH == null) return; // во время съёмки свет не меняем — яркость закреплена
            torch = !torch;
            bTorch.setText(torch ? "Фонарик ✓" : "Фонарик");
            camH.post(this::startAutoPreview);
        });
        writer.execute(this::moveOldDebug);
        writer.execute(() -> salvageLeftovers(""));   // остатки сеанса, который телефон прервал

        // один поток камеры и один поток датчиков на всё время жизни экрана: закрытие и открытие камеры
        // идут строго по очереди, даже если быстро уйти с экрана и вернуться
        camThread = new HandlerThread("cap-cam");
        camThread.start();
        camH = new Handler(camThread.getLooper());
        sensThread = new HandlerThread("cap-sens");
        sensThread.start();
        sensH = new Handler(sensThread.getLooper());
        yuvThread = new HandlerThread("cap-yuv");
        yuvThread.start();
        yuvH = new Handler(yuvThread.getLooper());

        preview.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override
            public void onSurfaceTextureAvailable(SurfaceTexture st, int w, int h) {
                if (resumed) openCameraIfAllowed();
            }

            @Override
            public void onSurfaceTextureSizeChanged(SurfaceTexture st, int w, int h) {
            }

            @Override
            public boolean onSurfaceTextureDestroyed(SurfaceTexture st) {
                return true;
            }

            @Override
            public void onSurfaceTextureUpdated(SurfaceTexture st) {
            }
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true;
        if (!scanning) photosOn = !LiveFusion.available || AppPrefs.photos(this);
        if (live3d != null) live3d.onResume();
        if (liveMesh != null) liveMesh.onResume();
        Sensor g = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        Sensor rv = sm.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (g != null) sm.registerListener(this, g, SensorManager.SENSOR_DELAY_FASTEST, sensH);
        if (rv != null) sm.registerListener(this, rv, SensorManager.SENSOR_DELAY_FASTEST, sensH);
        Sensor acc = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        if (acc != null) sm.registerListener(this, acc, SensorManager.SENSOR_DELAY_FASTEST, sensH);
        if (preview.isAvailable()) openCameraIfAllowed();
        ui.post(tick);
    }

    @Override
    protected void onPause() {
        resumed = false;
        ui.removeCallbacks(tick);
        if (scanning) { // уход с экрана завершает съёмку и сохраняет её описание
            scanning = false;
            bStart.setText("Старт");
            bTorch.setEnabled(true);
            final String path = scanPath, name = scanName;
            final LiveFusion f = lf;
            lf = null;
            afterScan = true;
            busyName = name;
            writer.execute(() -> afterScanJob(f, path, name, 0));
        }
        sm.unregisterListener(this);
        camH.post(this::closeCamera);
        live.cancel();
        if (live3d != null) live3d.onPause();
        if (liveMesh != null) liveMesh.onPause();
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        camThread.quitSafely();
        sensThread.quitSafely();
        yuvThread.quitSafely();
        meshPull.shutdown();
        writer.shutdown(); // дописать то, что в очереди, и остановиться
        super.onDestroy();
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] p, int[] r) {
        super.onRequestPermissionsResult(code, p, r);
        if (code == REQ_CAMERA && r.length > 0 && r[0] == PackageManager.PERMISSION_GRANTED && preview.isAvailable()) {
            openCameraIfAllowed();
        }
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    // ================================================================ камера

    private void openCameraIfAllowed() {
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return;
        }
        final Handler h = camH;
        if (h != null) h.post(this::openCamera);
    }

    private void openCamera() {
        if (dev != null || opening || !resumed) return;
        opening = true;
        try {
            cc = cm.getCameraCharacteristics(CAM);
            StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            jpegSize = CamKit.maxSize(map.getOutputSizes(ImageFormat.JPEG));
            prevSize = pick43(map.getOutputSizes(SurfaceTexture.class), 1600);
            float[] k = cc.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
            Size full = cc.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
            if (k != null && k[0] > 0 && full != null) {
                double s = (double) jpegSize.getWidth() / full.getWidth();
                fx = k[0] * s;
                fy = k[1] * s;
                cx = k[2] * s;
                cy = k[3] * s;
            }
            Integer so = cc.get(CameraCharacteristics.SENSOR_ORIENTATION);
            sensorOrient = so == null ? 90 : so;
            yuvSize = pickYuv(map.getOutputSizes(ImageFormat.YUV_420_888));
            double ys = (double) yuvSize.getWidth() / jpegSize.getWidth();
            yfx = fx * ys;
            yfy = fy * ys;
            ycx = (cx + 0.5) * ys - 0.5;
            ycy = (cy + 0.5) * ys - 0.5;
            yuv = ImageReader.newInstance(yuvSize.getWidth(), yuvSize.getHeight(), ImageFormat.YUV_420_888, 3);
            yuv.setOnImageAvailableListener(r -> {
                Image im = null;
                try {
                    im = r.acquireLatestImage();
                    if (im == null) return;
                    LiveFusion f = lf;
                    if (f != null && scanning) {
                        // середина выдержки и считывания строк — по тем же часам, что гироскоп
                        f.frame(im, im.getTimestamp() + lockedExp / 2 + skewNs / 2);
                    }
                } catch (Throwable t) {
                    camError = "видео: " + t;
                } finally {
                    if (im != null) im.close();
                }
            }, yuvH);
            ui.post(() -> preview.setAspect(prevSize.getHeight(), prevSize.getWidth())); // портрет: ширина:высота = 3:4
            jpeg = ImageReader.newInstance(jpegSize.getWidth(), jpegSize.getHeight(), ImageFormat.JPEG, BURST + 1);
            jpeg.setOnImageAvailableListener(r -> {
                Image im = null;
                try {
                    im = r.acquireNextImage();
                    if (im == null) return;
                    ByteBuffer bb = im.getPlanes()[0].getBuffer();
                    byte[] arr = new byte[bb.remaining()];
                    bb.get(arr);
                    long ts = im.getTimestamp();
                    synchronized (pendImg) {
                        pendImg.put(ts, arr);
                    }
                    tryPair(ts);
                } catch (Throwable t) {
                    camError = "снимок: " + t;
                } finally {
                    if (im != null) im.close();
                }
            }, camH);
            cm.openCamera(CAM, new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice d) {
                    opening = false;
                    if (!resumed) { // пока открывалась, с экрана ушли
                        d.close();
                        return;
                    }
                    dev = d;
                    camError = null;
                    createSession();
                }

                @Override
                public void onDisconnected(CameraDevice d) {
                    opening = false;
                    camError = "камеру забрало другое приложение";
                    d.close();
                    dev = null;
                }

                @Override
                public void onError(CameraDevice d, int e) {
                    opening = false;
                    camError = "камера: ошибка " + e + (e == 4 ? " (сбой драйвера — подождите полминуты или перезагрузите телефон)" : "");
                    d.close();
                    dev = null;
                }
            }, camH);
        } catch (Throwable t) {
            opening = false;
            camError = "камера не открылась: " + t;
        }
    }

    private void createSession() {
        try {
            SurfaceTexture st = preview.getSurfaceTexture();
            if (st == null) {
                camError = "нет поверхности для просмотра";
                return;
            }
            st.setDefaultBufferSize(prevSize.getWidth(), prevSize.getHeight());
            prevSurface = new Surface(st);
            SessionConfiguration sc = new SessionConfiguration(SessionConfiguration.SESSION_REGULAR,
                    Arrays.asList(new OutputConfiguration(prevSurface), new OutputConfiguration(jpeg.getSurface()),
                            new OutputConfiguration(yuv.getSurface())),
                    camH::post, new CameraCaptureSession.StateCallback() {
                @Override
                public void onConfigured(CameraCaptureSession s) {
                    ss = s;
                    startAutoPreview();
                }

                @Override
                public void onConfigureFailed(CameraCaptureSession s) {
                    camError = "камера отклонила настройку потоков";
                }
            });
            dev.createCaptureSession(sc);
        } catch (Throwable t) {
            camError = "сессия: " + t;
        }
    }

    private void closeCamera() {
        try {
            if (ss != null) ss.close();
        } catch (Throwable ignored) {
        }
        ss = null;
        try {
            if (dev != null) dev.close(); // закрытие камеры гасит и фонарик
        } catch (Throwable ignored) {
        }
        dev = null;
        if (jpeg != null) jpeg.close();
        jpeg = null;
        if (yuv != null) yuv.close();
        yuv = null;
        if (prevSurface != null) prevSurface.release();
        prevSurface = null;
    }

    private final CameraCaptureSession.CaptureCallback prevCb = new CameraCaptureSession.CaptureCallback() {
        @Override
        public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest rq, TotalCaptureResult r) {
            lastPrev = r;
            Long sk = r.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW);
            if (sk != null) skewNs = sk;
        }
    };

    /** Просмотр с автоматикой: камера сама подбирает яркость, фокус и цвет. */
    private void startAutoPreview() {
        if (ss == null || dev == null) return;
        try {
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(prevSurface);
            b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
            b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
            b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            b.set(CaptureRequest.CONTROL_AWB_MODE, CaptureRequest.CONTROL_AWB_MODE_AUTO);
            common(b);
            ss.setRepeatingRequest(b.build(), prevCb, camH);
        } catch (Throwable t) {
            camError = "просмотр: " + t;
        }
    }

    private void common(CaptureRequest.Builder b) {
        b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);
        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
        b.set(CaptureRequest.FLASH_MODE, torch ? CaptureRequest.FLASH_MODE_TORCH : CaptureRequest.FLASH_MODE_OFF);
    }

    /** Всё закреплено: одна и та же выдержка, чувствительность, фокус и баланс белого для всех снимков. */
    private void locked(CaptureRequest.Builder b) {
        b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_OFF);
        b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, lockedExp);
        b.set(CaptureRequest.SENSOR_SENSITIVITY, lockedIso);
        b.set(CaptureRequest.SENSOR_FRAME_DURATION, Math.max(lockedExp, 33_333_333L));
        b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
        b.set(CaptureRequest.LENS_FOCUS_DISTANCE, lockedFocus);
        b.set(CaptureRequest.CONTROL_AWB_MODE, CaptureRequest.CONTROL_AWB_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AWB_LOCK, true);
        common(b);
    }

    // ================================================================ съёмка

    /**
     * Та же яркость, что выбрала автоматика (выдержка × чувствительность), но короче выдержка — меньше смаз.
     * Сначала 1/100 с; если для неё нужна чувствительность выше 1600 — выдержка удлиняется до 1/50 с.
     * Возвращает {выдержка нс, чувствительность, 1 если света всё равно не хватает}.
     */
    static long[] plan(double light) {
        long exp = (long) Math.min(light / 100, EXP_SHORT_NS); // при ярком свете автоматика сама даёт короткую выдержку
        exp = Math.max(exp, 100_000L);
        double iso = light / exp;
        if (iso > ISO_SOFT) {
            exp = (long) Math.min(EXP_LONG_NS, Math.max(EXP_SHORT_NS, light / ISO_SOFT));
            iso = light / exp;
        }
        boolean dark = iso > ISO_MAX;
        return new long[]{exp, Math.round(Math.max(50, Math.min(iso, ISO_MAX))), dark ? 1 : 0};
    }

    private void startScan() {
        if (afterScan) {
            long now = android.os.SystemClock.elapsedRealtime();
            Refine r = activeRefine;
            if (r != null && now - lastBusyTap < 5000) {
                r.cancel();
                lastBusyTap = 0;
                busyHint = "прерываю уточнение — останется живая модель";
            } else {
                lastBusyTap = now;
                busyHint = r != null ? "новая съёмка — после уточнения; прервать его: ещё раз «Старт» в течение 5 с (останется живая модель)"
                        : "новая съёмка — после того как сохранится прошлая";
            }
            return;
        }
        TotalCaptureResult r = lastPrev;
        if (ss == null || r == null) {
            camError = "камера ещё не готова";
            return;
        }
        Long e = r.get(CaptureResult.SENSOR_EXPOSURE_TIME);
        Integer s = r.get(CaptureResult.SENSOR_SENSITIVITY);
        Float f = r.get(CaptureResult.LENS_FOCUS_DISTANCE);
        if (e == null || s == null || f == null) {
            camError = "камера не сообщила выдержку или фокус";
            return;
        }
        long[] pl = plan((double) e * s);
        lockedExp = pl[0];
        Range<Integer> isoR = cc.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE);
        lockedIso = (int) Math.max(isoR == null ? 50 : isoR.getLower(), Math.min(pl[1], isoR == null ? ISO_MAX : isoR.getUpper()));
        dark = pl[2] == 1;
        lockedFocus = f;
        scanName = nextScanName();
        scanPath = "Download/Scan3D/" + scanName;
        photoDir = new File(getFilesDir(), "photos/" + scanName);
        //noinspection ResultOfMethodCallIgnored
        photoDir.mkdirs();
        liveSaved = "";
        if (LiveFusion.available) {
            File root = new File(getFilesDir(), "live");
            // рабочие папки прошлых съёмок: после того как поток записи упакует их архивы (он идёт по очереди)
            final String keepName = scanName;
            writer.execute(() -> salvageLeftovers(keepName));
            File dir = new File(root, scanName);
            dir.mkdirs();
            double focusM = lockedFocus > 0.05f ? 1.0 / lockedFocus : 0;
            final double fr = focalRatio(); // фокусное, уточнённое по снимкам прошлых съёмок
            // Якоря (резкие снимки живой съёмки) — пока выключены, см. ANCHORS.
            final boolean withAnchors = ANCHORS;
            LiveFusion lfn = new LiveFusion(yuvSize.getWidth(), yuvSize.getHeight(), yfx * fr, yfy * fr, ycx, ycy, focusM, lockedExp,
                    sensorOrient, dir.getAbsolutePath(), withAnchors);
            float[] q;
            synchronized (qLock) {
                q = qNow.clone();
            }
            // «вверх» в осях телефона: третья строка матрицы поворота телефон → мир
            lfn.setUp(2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[2] * q[3] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
            meshVer = 0;
            volShown = null;
            lf = lfn;
            anchorLf = withAnchors ? lfn : null;
            anchorsThisScan = withAnchors;
            if (withAnchors) live.start(scanName, fx, cx, cy, true); // фокусное в расчёт снимков — заводское: так видна поправка
            liveNote = fr != 1.0 ? String.format(Locale.US, "фокусное уточнено по прошлой съёмке: ×%.3f", fr) : "";
            ui.post(() -> {
                liveMesh.clear();
                liveMesh.setCamera(yfx * fr, yuvSize.getWidth(), yuvSize.getHeight(), sensorOrient);
                liveMesh.setSource(lfn::pose);
                liveMesh.setFollow(true);
                liveMesh.setVisibility(android.view.View.VISIBLE);
            });
        } else {
            anchorsThisScan = false;
            live.start(scanName, fx, cx, cy, false);
            liveNote = "живое облако: появится после 3 снимков";
            ui.post(() -> {
                live3d.setCloud(null);
                live3d.setVisibility(android.view.View.INVISIBLE);
            });
        }
        try {
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(prevSurface);
            if (lf != null) b.addTarget(yuv.getSurface()); // видео для своей живой модели
            locked(b);
            ss.setRepeatingRequest(b.build(), prevCb, camH);
        } catch (Throwable t) {
            camError = "закрепление настроек: " + t;
            LiveFusion bad = lf;
            lf = null;
            if (bad != null) bad.release();
            return;
        }
        shots = 0;
        blurred = 0;
        synchronized (framesCsv) {
            framesCsv.setLength(0);
            framesCsv.append("idx,file,t_ns,exp_ns,iso,focus_dptr,af_dac,skew_ns,max_rate_dps,blur_px,qw,qx,qy,qz,torch,burst_blurs_px\n");
        }
        synchronized (gyroCsv) {
            gyroCsv.setLength(0);
            gyroCsv.append("t_ns,wx,wy,wz\n");
        }
        synchronized (accelCsv) {
            accelCsv.setLength(0);
            accelCsv.append("t_ns,ax,ay,az\n");   // м/с², оси телефона, с весом (как отдаёт датчик)
        }
        liveState = -1;
        lostSinceMs = 0;
        synchronized (qLock) {
            qLast = null;
        }
        inFlight = false;
        scanning = true;
        ui.post(() -> {
            bStart.setText("Стоп");
            bTorch.setEnabled(false);
        });
    }

    private void stopScan() {
        if (!scanning) return;
        scanning = false;
        ui.post(() -> {
            bStart.setText("Старт");
            bTorch.setEnabled(true);
        });
        // даём долететь снимку, который мог быть в пути, затем пишем описание съёмки
        final String path = scanPath, name = scanName;
        final LiveFusion f = lf;
        lf = null; // кадры больше не идут в модель
        if (f != null) liveNote = "достраиваю модель и сохраняю…";
        afterScan = true;   // до конца записи и уточнения новую съёмку не начинать
        busyName = name;
        writer.execute(() -> afterScanJob(f, path, name, f != null ? 0 : 1500));
        startAutoPreview();
    }

    // ---- серия: на каждый снимок камера делает BURST кадров подряд, сохраняется самый резкий по гироскопу
    private static final int BURST = 3;
    private static final class Cand {
        long ts, exp, skew;
        byte[] img;
        TotalCaptureResult r;
        double blur, rate;
    }
    private int burstSeq;
    private final Map<Integer, java.util.List<Cand>> groups = new HashMap<>();
    private final Map<Integer, Integer> groupExpected = new HashMap<>();
    private final Map<Long, Integer> tsGroup = new HashMap<>();

    /** Серия снимков с закреплёнными настройками; вызывается в потоке камеры. */
    private void shoot() {
        if (ss == null || dev == null || jpeg == null) {
            inFlight = false;
            return;
        }
        try {
            final int g = ++burstSeq;
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            b.addTarget(jpeg.getSurface());
            // кадр видео — в тот же миг, что снимок: слежение не прерывается на время серии, и положение камеры
            // в момент снимка известно точно (это и делает снимок якорем)
            if (lf != null && yuv != null) b.addTarget(yuv.getSurface());
            locked(b);
            b.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
            b.set(CaptureRequest.JPEG_ORIENTATION, 0); // все снимки в одной ориентации матрицы — под одну калибровку
            b.setTag(g);
            CaptureRequest req = b.build();
            java.util.List<CaptureRequest> burst = new java.util.ArrayList<>();
            for (int i = 0; i < BURST; i++) burst.add(req);
            synchronized (pendImg) {
                groups.put(g, new java.util.ArrayList<>());
                groupExpected.put(g, BURST);
            }
            ss.captureBurst(burst, new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest rq, TotalCaptureResult r) {
                    Long ts = r.get(CaptureResult.SENSOR_TIMESTAMP);
                    if (ts == null) {
                        dropOne(g);
                        return;
                    }
                    synchronized (pendImg) {
                        pendRes.put(ts, r);
                        tsGroup.put(ts, g);
                    }
                    tryPair(ts);
                }

                @Override
                public void onCaptureFailed(CameraCaptureSession s, CaptureRequest rq, CaptureFailure f) {
                    camError = "кадр серии не удался (причина " + f.getReason() + ")";
                    dropOne(g);
                }
            }, camH);
        } catch (Throwable t) {
            camError = "снимок: " + t;
            inFlight = false;
        }
    }

    private void dropOne(int g) {
        synchronized (pendImg) {
            Integer e = groupExpected.get(g);
            if (e != null) groupExpected.put(g, e - 1);
        }
        maybeFinish(g);
    }

    /** Когда пришли и картинка, и описание кадра — считаем смаз по гироскопу и кладём кадр в его серию. */
    private void tryPair(long ts) {
        TotalCaptureResult r;
        byte[] img;
        Integer g;
        synchronized (pendImg) {
            if (!pendRes.containsKey(ts) || !pendImg.containsKey(ts)) return;
            r = pendRes.remove(ts);
            img = pendImg.remove(ts);
            g = tsGroup.remove(ts);
        }
        Cand c = new Cand();
        c.ts = ts;
        c.img = img;
        c.r = r;
        Long expL = r.get(CaptureResult.SENSOR_EXPOSURE_TIME);
        c.exp = expL == null ? lockedExp : expL;
        Long skewL = r.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW);
        c.skew = skewL == null ? 0 : skewL;
        c.rate = maxRateBetween(ts, ts + c.skew + c.exp); // рад/с за время экспонирования всех строк
        c.blur = c.rate * c.exp * 1e-9 * fx;
        if (g == null) return;
        synchronized (pendImg) {
            java.util.List<Cand> list = groups.get(g);
            if (list == null) return;
            list.add(c);
        }
        maybeFinish(g);
    }

    private void maybeFinish(int g) {
        java.util.List<Cand> list;
        synchronized (pendImg) {
            list = groups.get(g);
            Integer e = groupExpected.get(g);
            if (list == null || e == null || list.size() < e) return;
            groups.remove(g);
            groupExpected.remove(g);
        }
        if (list.isEmpty()) {
            inFlight = false;
            return;
        }
        Cand best = list.get(0);
        StringBuilder all = new StringBuilder();
        for (Cand c : list) {
            if (c.blur < best.blur) best = c;
            if (all.length() > 0) all.append(';');
            all.append(String.format(Locale.US, "%.1f", c.blur));
        }
        finishShot(best, all.toString());
    }

    /** Сохранение лучшего кадра серии и строка в frames.csv. */
    private void finishShot(Cand c, String burstBlurs) {
        final String path = scanPath;
        int idx = ++shots;
        String file = String.format(Locale.US, "img_%04d.jpg", idx);
        TotalCaptureResult r = c.r;
        if (c.blur > BLUR_MAX_PX) blurred++;
        String dac = CamKit.val(r, CamKit.findKey(r, "com.xiaomi.factoryinfo.afDac")).replaceAll("[\\[\\] ]", "").replace(',', ';'); // запятая сломала бы столбцы CSV
        float[] q = capQ != null ? capQ : new float[]{1, 0, 0, 0};
        synchronized (qLock) {
            qLast = q;
        }
        synchronized (framesCsv) {
            framesCsv.append(String.format(Locale.US, "%d,%s,%d,%d,%s,%s,%s,%d,%.2f,%.2f,%.6f,%.6f,%.6f,%.6f,%d,%s\n",
                    idx, file, c.ts, c.exp, r.get(CaptureResult.SENSOR_SENSITIVITY), r.get(CaptureResult.LENS_FOCUS_DISTANCE),
                    dac, c.skew, Math.toDegrees(c.rate), c.blur, q[0], q[1], q[2], q[3], torch ? 1 : 0, burstBlurs));
        }
        final byte[] img = c.img;
        // сразу в папку приложения (до снятия «в пути»: упаковка в конце съёмки ждёт именно этого)
        if (!writePhoto(photoDir, file, img)) writer.execute(() -> save(path, file, "image/jpeg", img)); // запас — прямо в Загрузки
        inFlight = false;
        final double lim = anchorsThisScan ? BLUR_ANCHOR_PX : BLUR_MAX_PX;
        if (c.blur <= lim) { // только резкие
            if (!LiveFusion.available) {
                live.addImage(file, img); // запасное облако
            } else if (anchorsThisScan) {
                LiveFusion af = anchorLf;
                if (af != null) {
                    af.anchorPhoto(idx, c.ts + c.exp / 2 + c.skew / 2); // тот же отсчёт времени, что у кадров видео
                    live.addImage(file, img);
                }
            }
        }
        final boolean bad = c.blur > lim;
        final double blur = c.blur;
        ui.post(() -> {
            preview.performHapticFeedback(bad ? HapticFeedbackConstants.REJECT : HapticFeedbackConstants.CONFIRM);
            lastShotNote = bad ? String.format(Locale.US, "снимок %d смазан (%.1f пкс) — %s", idx, blur,
                    photosOn ? "замрите, переснимет отсюда же" : "замрите и нажмите «Снимок» ещё раз") : "";
        });
        if (bad) {
            synchronized (qLock) {
                qLast = null; // смазанный не считается: следующий снимок — с того же места, как только замрёте
            }
        }
    }

    /** Выполняется в потоке записи. */
    /** Архив для разбора: где он в Загрузках и из чего собран (после уточнения его переписывают тем же файлом). */
    private static final class Razbor {
        Uri uri;
        List<Zips.Item> items;
    }

    private Razbor writeMeta(String path, String name, long delayMs) {
        if (delayMs > 0) {
            try {
                Thread.sleep(delayMs);
            } catch (InterruptedException ignored) {
            }
        }
        for (int i = 0; i < 60 && inFlight; i++) { // снимок, который ещё в пути, должен успеть лечь в папку
            try {
                Thread.sleep(50);
            } catch (InterruptedException ignored) {
            }
        }
        String frames, gyro;
        synchronized (framesCsv) {
            frames = framesCsv.toString();
        }
        synchronized (gyroCsv) {
            gyro = gyroCsv.toString();
        }
        String accel;
        synchronized (accelCsv) {
            accel = accelCsv.toString();
        }
        final int n = shots, bl = blurred;
        String cams = "# COLMAP cameras.txt: номинальная калибровка из камеры телефона (не измерена)\n"
                + "# CAMERA_ID MODEL WIDTH HEIGHT fx fy cx cy\n"
                + String.format(Locale.US, "1 PINHOLE %d %d %.3f %.3f %.3f %.3f\n", jpegSize.getWidth(), jpegSize.getHeight(), fx, fy, cx, cy);
        String info = "Scan3D съёмка " + name + "\n"
                + "телефон: " + Build.MANUFACTURER + " " + Build.MODEL + ", Android " + Build.VERSION.RELEASE + "\n"
                + "камера: " + CAM + " (основная), снимки " + jpegSize + ", стабилизатор выкл\n"
                + String.format(Locale.US, "выдержка %.2f мс, ISO %d, фокус %.3f дптр (около %s), фонарик %s\n",
                lockedExp / 1e6, lockedIso, lockedFocus, distCm(lockedFocus), torch ? "вкл" : "выкл")
                + (dark ? "ВНИМАНИЕ: света было мало, снимки темнее нормы\n" : "")
                + String.format(Locale.US, "шаг поворота %.0f°, допустимый смаз %.1f пкс\n", STEP_DEG, BLUR_MAX_PX)
                + "снимков: " + n + ", из них смазанных: " + bl + "\n"
                + "В папке скана: <скан>_model.ply — модель; <скан>_razbor.zip — для разбора (журнал, путь камеры, кадры с\n"
                + "глубинами, гироскоп, акселерометр, это описание); <скан>_photos.zip — снимки с frames.csv и cameras.txt\n"
                + "(если снимали).\n";
        String err = null;
        // снимки — одним архивом, вместе с их описанием и калибровкой (их читает «Расчёт»)
        File pd = new File(getFilesDir(), "photos/" + name);
        File[] ph = pd.listFiles((d, nm) -> nm.startsWith("img_") && nm.endsWith(".jpg"));
        if (ph != null && ph.length > 0) {
            Arrays.sort(ph);
            List<Zips.Item> items = new ArrayList<>();
            items.add(Zips.Item.text("frames.csv", frames));   // первыми: список читает их, не листая снимки
            items.add(Zips.Item.text("cameras.txt", cams));
            for (File f : ph) items.add(Zips.Item.file(f.getName(), f));
            String e = Zips.toDownloads(this, path, name + "_photos.zip", items);
            if (e != null) err = "снимки не сохранены: " + e;
        }
        deleteRec(pd);
        // всё для разбора — одним архивом: описание, гироскоп, а при живой модели — журнал, путь камеры, точки
        // слежения и кадры с глубинами (кадры — JPEG)
        File work = new File(getFilesDir(), "live/" + name);
        List<Zips.Item> rz = new ArrayList<>();
        rz.add(Zips.Item.text("scan.txt", info));
        rz.add(Zips.Item.text("gyro.csv", gyro));
        rz.add(Zips.Item.text("accel.csv", accel));
        if (n > 0) rz.add(Zips.Item.text("frames.csv", frames));
        for (String fn : new String[]{"live_log.txt", "trajectory.csv", "track_points.ply", "anchors_cameras.json", "refine_poses.csv"})
            rz.add(Zips.Item.file(fn, new File(work, fn)));
        for (String fn : new String[]{"poses.csv", "refine_log.txt", "pairs.txt"})
            rz.add(Zips.Item.file("sfm/" + fn, new File(work, "sfm/" + fn)));
        File[] kf = new File(work, "kf").listFiles();
        if (kf != null) {
            Arrays.sort(kf);
            for (File f : kf) rz.add(f.getName().endsWith(".ppm") ? Zips.Item.frame("kf/" + f.getName(), f) : Zips.Item.file("kf/" + f.getName(), f));
        }
        String[] e2 = new String[1];
        Razbor res = new Razbor();
        res.items = rz;
        res.uri = Zips.toDownloadsUri(this, path, name + "_razbor.zip", rz, e2);
        if (res.uri == null) err = (err == null ? "" : err + "; ") + "архив для разбора не сохранён: " + e2[0];
        if (err != null) camError = err;
        ui.post(() -> lastShotNote = n > 0 ? "Снимков " + n + ", смазанных " + bl : "");
        return res;   // рабочую папку удалит afterScanJob — после уточнения
    }

    /** Имя папки скана: номер по порядку, дата, время — «013_03.12.2026_09-30». */
    private String nextScanName() {
        android.content.SharedPreferences sp = getSharedPreferences("scans", MODE_PRIVATE);
        int no = sp.getInt("last_no", -1);
        if (no < 0) no = countScanFolders(); // первый раз — продолжаем счёт уже сделанных сканов
        no++;
        sp.edit().putInt("last_no", no).apply();
        return String.format(Locale.US, "%03d_%s", no, new java.text.SimpleDateFormat("dd.MM.yyyy_HH-mm", Locale.US).format(new java.util.Date()));
    }

    /** Сколько папок сканов уже есть в Загрузки/Scan3D (видны приложению). */
    private int countScanFolders() {
        java.util.Set<String> names = new java.util.HashSet<>();
        try (android.database.Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI,
                new String[]{MediaStore.MediaColumns.RELATIVE_PATH}, MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?",
                new String[]{"Download/Scan3D/%"}, null)) {
            while (c != null && c.moveToNext()) {
                String[] parts = c.getString(0).split("/");
                if (parts.length >= 3 && !parts[2].equals("probe")) names.add(parts[2]);
            }
        } catch (Throwable ignored) {
        }
        return names.size();
    }

    /**
     * В 0.18 данные для разбора лежали в папке приложения (files/scans/<скан>). Переложить их архивом
     * <скан>_razbor.zip в папку скана в Загрузках — всё по съёмке в одном месте. Выполняется в потоке записи.
     */
    private void moveOldDebug() {
        File[] dirs = new File(getFilesDir(), "scans").listFiles(File::isDirectory);
        if (dirs == null || dirs.length == 0) return;
        int moved = 0;
        for (File d : dirs) {
            String name = d.getName();
            List<Zips.Item> rz = new ArrayList<>();
            for (String fn : new String[]{"scan.txt", "gyro.csv", "frames.csv", "live_log.txt", "trajectory.csv"})
                rz.add(Zips.Item.file(fn, new File(d, fn)));
            rz.add(Zips.Item.file("track_points.ply", new File(d, "live_points.ply"))); // в 0.18 так назывались точки слежения
            rz.add(Zips.Item.zipContents("kf", new File(d, "live_kf.zip")));
            if (Zips.toDownloads(this, "Download/Scan3D/" + name, name + "_razbor.zip", rz) == null) {
                deleteRec(d);
                moved++;
            }
        }
        if (moved > 0) {
            final int m = moved;
            ui.post(() -> lastShotNote = "Данные для разбора прежних сканов (" + m + ") переложены в их папки в Загрузки/Scan3D.");
        }
    }

    private void save(String relPath, String name, String mime, byte[] data) {
        try {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
            v.put(MediaStore.MediaColumns.MIME_TYPE, mime);
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, relPath);
            Uri u = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (u == null) throw new java.io.IOException("Загрузки не приняли файл");
            try (OutputStream os = getContentResolver().openOutputStream(u)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                os.write(data);
            }
        } catch (Throwable t) {
            camError = "не сохранён " + name + ": " + t;
        }
    }

    // ================================================================ датчики

    @Override
    public void onSensorChanged(SensorEvent e) {
        if (e.sensor.getType() == Sensor.TYPE_GAME_ROTATION_VECTOR) {
            synchronized (qLock) {
                SensorManager.getQuaternionFromVector(qNow, e.values);
            }
            return;
        }
        if (e.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            if (scanning)
                synchronized (accelCsv) {
                    accelCsv.append(e.timestamp).append(',').append(e.values[0]).append(',').append(e.values[1]).append(',')
                            .append(e.values[2]).append('\n');
                }
            return;
        }
        if (e.sensor.getType() != Sensor.TYPE_GYROSCOPE) return;
        float wx = e.values[0], wy = e.values[1], wz = e.values[2];
        float w = (float) Math.sqrt(wx * wx + wy * wy + wz * wz);
        long t = e.timestamp;
        synchronized (gT) {
            gT[gHead] = t;
            gW[gHead] = w;
            gHead = (gHead + 1) % gT.length;
            if (gCount < gT.length) gCount++;
        }
        rateNowDps = Math.toDegrees(w);
        if (!scanning) return;
        LiveFusion lfn = lf;
        if (lfn != null) lfn.gyro(t, wx, wy, wz);
        synchronized (gyroCsv) {
            gyroCsv.append(t).append(',').append(wx).append(',').append(wy).append(',').append(wz).append('\n');
        }
        double ang;
        float[] qn;
        synchronized (qLock) {
            qn = qNow.clone();
            ang = qLast == null ? 999 : angleDeg(qn, qLast);
        }
        angleSinceLast = ang;
        if (inFlight && System.nanoTime() - inFlightSince > 6_000_000_000L) inFlight = false; // серия потерялась
        if (!photosOn || inFlight || ang < STEP_DEG) {
            waitingStill = false;
            return;
        }
        // поворота достаточно — ждём, пока телефон замрёт настолько, чтобы смаз был меньше допуска
        double limit = (anchorsThisScan ? BLUR_ANCHOR_PX : BLUR_MAX_PX) / (lockedExp * 1e-9 * fx); // рад/с
        boolean still = maxRateBetween(t - STILL_WINDOW_NS, t) < limit;
        waitingStill = !still;
        if (still && camH != null) {
            capQ = qn;
            inFlight = true;
            inFlightSince = System.nanoTime();
            camH.post(this::shoot);
        }
    }

    @Override
    public void onAccuracyChanged(Sensor s, int a) {
    }

    private double maxRateBetween(long t0, long t1) {
        double m = 0;
        synchronized (gT) {
            for (int i = 0; i < gCount; i++) {
                int k = (gHead - 1 - i + gT.length) % gT.length;
                long t = gT[k];
                if (t < t0) break;
                if (t <= t1 && gW[k] > m) m = gW[k];
            }
        }
        return m;
    }

    private static double angleDeg(float[] a, float[] b) {
        double d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
        return Math.toDegrees(2 * Math.acos(Math.min(1, d)));
    }

    // ================================================================ экран

    private volatile String lastShotNote = "";

    private final Runnable tick = new Runnable() {
        @Override
        public void run() {
            StringBuilder s = new StringBuilder();
            if (camError != null) s.append("! ").append(camError).append("\n\n");
            if (!scanning) {
                TotalCaptureResult r = lastPrev;
                if (r != null) {
                    Long e = r.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                    Integer iso = r.get(CaptureResult.SENSOR_SENSITIVITY);
                    Float f = r.get(CaptureResult.LENS_FOCUS_DISTANCE);
                    if (e != null && iso != null) {
                        long[] pl = plan((double) e * iso);
                        String verdict = pl[2] == 1 ? "МАЛО — включите весь свет или «Фонарик»"
                                : pl[0] > EXP_SHORT_NS ? "терпимо — замирать придётся дольше"
                                : "хорошо";
                        s.append("Свет: ").append(verdict).append('\n');
                    }
                    if (f != null) s.append("До предмета по фокусу: ").append(distCm(f)).append('\n');
                }
                if (LiveFusion.available) {
                    s.append("\nКАК СНИМАТЬ (модель строится сразу)\n"
                            + "1. Матовый предмет с рисунком, в центре кадра, резко.\n"
                            + "2. «Старт» — и плавно сдвиньтесь вбок на ладонь, пока не загорятся зелёные точки.\n"
                            + "3. Медленно обходите предмет по кругу, не останавливаясь. Модель растёт в окне справа.\n"
                            + "4. Касание окна — облёт модели пальцем. «Стоп» — модель уточняется по кадрам (минута-две) и сохраняется.\n"
                            + "Держите 20–30 см до предмета, без рывков. Телефон дрожит и строка красная — слежение потеряно: "
                            + "вернитесь туда, где всё шло хорошо, и замрите.\n"
                            + "Кнопка «Цвет»/«Изучено»: красное — смотрели мало, зелёное — достаточно. "
                            + "Чем дольше и ближе смотрите на место, тем точнее там форма и цвет.\n"
                            + "5. «Сканы» — готовые модели: посмотреть, отправить почтой или в мессенджер, удалить.\n"
                            + "6. Снимки для точного «Расчёта» — по желанию: кнопка «Снимок» или в «Настройках» — «Снимки во время "
                            + "съёмки» (сам каждые 10°).\n"
                            + "7. «Настройки» — снимки во время съёмки, уточнение после «Стоп», калибровка, зонд, «Навести порядок», "
                            + "«О программе» с версией.\n"
                            + "Папка скана — Загрузки/Scan3D/<номер_дата_время>: модель, архив для разбора и снимки, если были.\n");
                    if (!liveSaved.isEmpty()) s.append('\n').append(liveSaved).append('\n');
                } else {
                    s.append("\nКАК СНИМАТЬ\n"
                            + "1. Матовый предмет с рисунком, лучше на ковре.\n"
                            + "2. Предмет в центре, резко — «Старт».\n"
                            + "3. Шаг вокруг — замри — телефон дрогнул — следующий шаг.\n"
                            + "4. Два круга (сверху и сбоку), 30–40 снимков — «Стоп».\n"
                            + "5. «Расчёт» → верхняя съёмка.\n");
                    if (LiveFusion.loadError != null) s.append("\n(своя живая модель не загрузилась: ").append(LiveFusion.loadError).append(")\n");
                }
            } else if (lf != null) {
                liveStatus(s);
                if (photosOn || shots > 0) {
                    s.append(String.format(Locale.US, anchorsThisScan ? "\nснимков-якорей %d" : "\nснимков %d", shots));
                    if (inFlight) s.append(" — снимаю…");
                    else if (waitingStill) s.append(" — ✋ замрите для снимка");
                    s.append('\n');
                }
                s.append(String.format(Locale.US, "выдержка 1/%.0f с, ISO %d, фокус %s%s\n",
                        1e9 / lockedExp, lockedIso, distCm(lockedFocus), dark ? "  — МАЛО СВЕТА" : ""));
            } else {
                s.append(String.format(Locale.US, "СНЯТО: %d из 30–40   (смазанных %d)\n", shots, blurred));
                double a = angleSinceLast;
                if (inFlight) s.append("\n   ✓ снимаю…\n");
                else if (waitingStill) s.append("\n   ✋ ЗАМРИТЕ\n");
                else if (a >= 999) s.append("\n   ✋ замрите — первый снимок\n");
                else s.append(String.format(Locale.US, "\n   → шагайте дальше по кругу (%.0f° из %.0f°)\n", Math.min(a, STEP_DEG), STEP_DEG));
                s.append(String.format(Locale.US, "\nвыдержка 1/%.0f с, ISO %d, фокус %s%s\n",
                        1e9 / lockedExp, lockedIso, distCm(lockedFocus), dark ? "  — МАЛО СВЕТА" : ""));
            }
            if (!lastShotNote.isEmpty()) s.append('\n').append(lastShotNote).append('\n');
            String note = afterScan && !workNote.isEmpty() ? workNote + busyElapsed() : liveNote;
            if (afterScan && !busyHint.isEmpty() && android.os.SystemClock.elapsedRealtime() - lastBusyTap < 5000)
                note = note + "\n" + busyHint;
            else if (afterScan && busyHint.startsWith("прерываю")) note = note + "\n" + busyHint;
            else busyHint = "";
            if (!note.isEmpty()) s.append('\n').append(note).append('\n');
            status.setText(s);
            lostAlarm();
            LiveFusion f = lf;
            overlay.set(f != null ? f.tracks() : null, sensorOrient, yuvSize == null ? 640 : yuvSize.getWidth(),
                    yuvSize == null ? 480 : yuvSize.getHeight());
            if (f != null && !meshPulling) {
                meshPulling = true;
                meshPull.execute(() -> {
                    try {
                        pullMesh(f);
                    } finally {
                        meshPulling = false;
                    }
                });
            }
            if (resumed) ui.postDelayed(this, 150);
        }
    };

    /**
     * Слежение потеряно — телефон дрожит (сразу и потом раз в 2 с), строка состояния краснеет: без этого легко
     * снимать впустую (в скане ящика 03.12 после потери ушло 40 с из 75).
     */
    private void lostAlarm() {
        final boolean lost = scanning && lf != null && liveState >= 3;
        status.setBackgroundColor(lost ? 0xffffd6d6 : 0x00000000);
        if (!lost) {
            lostSinceMs = 0;
            return;
        }
        long now = android.os.SystemClock.uptimeMillis();
        if (lostSinceMs == 0) lostSinceMs = now;
        if (now - lastBuzzMs < 2000) return;
        lastBuzzMs = now;
        try {
            android.os.Vibrator v = getSystemService(android.os.Vibrator.class);
            if (v != null && v.hasVibrator())
                v.vibrate(android.os.VibrationEffect.createWaveform(new long[]{0, 150, 90, 150}, -1));
        } catch (Throwable ignored) {
        }
    }

    /** Строки состояния живой модели. */
    private void liveStatus(StringBuilder s) {
        LiveFusion f = lf;
        double[] st = f == null ? null : f.status();
        if (st == null) return;
        int state = (int) st[LiveFusion.ST_STATE];
        liveState = state;
        switch (state) {
            case 0:
                s.append("ЖИВАЯ МОДЕЛЬ: наведите на предмет с рисунком — мало заметных мест\n");
                break;
            case 1:
                s.append(String.format(Locale.US, "ЖИВАЯ МОДЕЛЬ: плавно сдвиньтесь вбок на ладонь (сдвиг %.1f° из 1,6°)\n",
                        st[LiveFusion.ST_INITPAR]));
                break;
            case 2:
                s.append("ЖИВАЯ МОДЕЛЬ: ✓ слежу — медленно обходите предмет по кругу\n");
                break;
            default:
                s.append("ЖИВАЯ МОДЕЛЬ: ✗ потерял — вернитесь чуть назад и замрите\n");
        }
        s.append(String.format(Locale.US, "кадров/с %.0f · точек %d, в модели %d · ключевых %d\n",
                st[LiveFusion.ST_FPS], (int) st[LiveFusion.ST_TRACKS], (int) st[LiveFusion.ST_MAPTRACKS], (int) st[LiveFusion.ST_KFS]));
        s.append(String.format(Locale.US, "карт глубины %d (%.0f мс) · сетка %.1f тыс. треугольников\n",
                (int) st[LiveFusion.ST_DEPTHS], st[LiveFusion.ST_MS_DEPTH], st[LiveFusion.ST_TRIS] / 1000.0));
        if (st[LiveFusion.ST_VOLSIDE] > 0)
            s.append(String.format(Locale.US, "куб модели %.0f см · слежение %.0f мс/кадр\n",
                    st[LiveFusion.ST_VOLSIDE] * 100, st[LiveFusion.ST_MS_TRACK]));
        if (st.length > LiveFusion.ST_ANCHOR_FIX && st[LiveFusion.ST_ANCHORS] > 0)
            s.append(String.format(Locale.US, "якоря: %d снимков · модель поправлена по ним до %.1f мм\n",
                    (int) st[LiveFusion.ST_ANCHORS], st[LiveFusion.ST_ANCHOR_FIX]));
    }

    /** Свежая сетка и куб — в окно модели (в фоновом потоке). */
    private void pullMesh(LiveFusion f) {
        double[] v = f.volume();
        if (v != null && v[3] > 0) {
            double[] old = volShown;
            if (old == null || old[3] != v[3] || old[4] != v[4]) {
                volShown = v;
                liveMesh.setVolume(v);
            }
        }
        Object[] out = new Object[2];
        int ver = f.mesh(meshVer, out);
        if (ver != meshVer && out[0] != null && out[1] != null) {
            meshVer = ver;
            liveMesh.setMesh((float[]) out[0], (int[]) out[1]);
        }
    }

    /** Достроить модель, переложить её файлы в Загрузки рядом со снимками. Выполняется в потоке записи. */
    /** Итог живой съёмки: модель, сохранённая в папку скана (живая), и что нужно для уточнения. */
    private static final class LiveResult {
        String sum = "", anchorNote = "";
        Uri model;
        double[] vol;
        File dir;
    }

    private LiveResult finishLive(LiveFusion f, String path, String name) {
        LiveResult res = new LiveResult();
        try {
            if (anchorsThisScan && f == anchorLf) {
                // последний расчёт по снимкам — ещё до завершения модели, чтобы она успела поправиться
                liveNote = "жду расчёт по снимкам (до 2 мин)…";
                if (!live.awaitIdle(120000)) res.anchorNote = "\nрасчёт по снимкам не успел — модель без последних якорей";
                File cj = live.camerasJson();
                byte[] data = cj != null && cj.exists() ? readAll(cj) : null;
                if (data != null) {
                    try (FileOutputStream os = new FileOutputStream(new File(f.dir, "anchors_cameras.json"))) {
                        os.write(data);
                    } catch (Throwable ignored) {
                    }
                }
            }
            res.sum = f.finish();
            if (f == anchorLf) anchorLf = null;
            pullMesh(f);
        } catch (Throwable t) {
            res.sum = "ошибка: " + t;
        }
        ui.post(() -> {
            liveMesh.setSource(null);
            liveMesh.setFollow(false); // после остановки — облёт готовой модели
        });
        res.dir = new File(f.dir);
        File mf = new File(res.dir, "live_model.ply");
        res.vol = f.volume();   // центр, сторона куба и «верх» в системе слежения — до release
        f.release();
        // живая модель — в папку скана сразу: если телефон прервёт уточнение, она останется
        res.model = mf.exists() ? saveFileUri(path, name + "_model.ply", mf) : null;
        return res;
    }

    /**
     * Всё после «Стоп», по порядку: живая модель → архивы (снимки, разбор) → уточнение модели → архив разбора
     * заново, с ходом уточнения. Архивы пишутся до уточнения: если телефон прервёт его, данные для разбора уже
     * лежат в папке скана. Новая съёмка не начинается, пока это не закончится (afterScan).
     */
    private void afterScanJob(LiveFusion f, String path, String name, long delayMs) {
        workSince = android.os.SystemClock.elapsedRealtime();
        WorkService.start(getApplicationContext());   // на переднем плане и без сна, пока это идёт
        try {
            LiveResult lr = null;
            if (f != null) {
                workNote = "достраиваю модель и сохраняю…";
                lr = finishLive(f, path, name);
            }
            workNote = "сохраняю архив для разбора…";
            Razbor rz = writeMeta(path, name, delayMs);
            String refNote = "";
            boolean refined = false;
            final boolean doRefine = lr != null && lr.model != null && AppPrefs.refine(this);
            if (doRefine) {
                refiningName = name;
                try {
                    double[] up = lr.vol != null && lr.vol.length >= 7 ? new double[]{lr.vol[4], lr.vol[5], lr.vol[6]} : null;
                    workNote = "уточняю модель по кадрам (до 7 мин)…";
                    Refine r = new Refine(this, lr.dir, st -> workNote = "уточняю модель: " + st);
                    activeRefine = r;
                    refNote = r.run(up);
                } catch (Throwable t) {
                    refNote = "уточнение: ошибка " + t;
                } finally {
                    activeRefine = null;
                }
                File rf = new File(lr.dir, "refined_model.ply");
                // уточнённая модель — на место живой (тот же файл); живая — в архив разбора
                refined = rf.exists() && rewrite(lr.model, rf);
                if (rz.uri != null) {
                    if (refined) rz.items.add(Zips.Item.file("live_model.ply", new File(lr.dir, "live_model.ply")));
                    workNote = "дописываю архив для разбора…";
                    String e = Zips.rewrite(this, rz.uri, rz.items);
                    if (e != null) camError = "архив для разбора не дописан: " + e;
                }
            }
            if (lr != null) {
                liveSaved = (lr.model != null ? "Скан " + name + " сохранён: Загрузки/Scan3D/" + name + "\n"
                        + (refined ? "Модель уточнена по кадрам. " : doRefine ? "Модель — живая (уточнить не вышло). " : "")
                        + "Посмотреть и отправить — кнопка «Сканы»."
                        : "Модель не получилась — журнал в Загрузки/Scan3D/" + name + "/" + name + "_razbor.zip")
                        + "\n" + lr.sum + lr.anchorNote + (refNote.isEmpty() ? "" : "\n" + refNote);
                liveNote = "";
            }
            deleteRec(new File(getFilesDir(), "live/" + name));
        } catch (Throwable t) {
            camError = "после съёмки: " + t;
        } finally {
            refiningName = "";
            workNote = "";
            busyName = "";
            workSince = 0;
            afterScan = false;
            WorkService.stop(getApplicationContext());
        }
    }

    /** Есть ли уже такой файл в папке Загрузок (чтобы не плодить копии с «(1)» в имени). */
    private boolean inDownloads(String rel, String fileName) {
        String r = rel.endsWith("/") ? rel : rel + "/";
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, new String[]{MediaStore.MediaColumns._ID},
                MediaStore.MediaColumns.RELATIVE_PATH + "=? AND " + MediaStore.MediaColumns.DISPLAY_NAME + "=?", new String[]{r, fileName}, null)) {
            return c != null && c.moveToFirst();
        } catch (Throwable t) {
            return true;   // не знаем — лучше не писать второй раз
        }
    }

    /**
     * Остатки прерванных сеансов (телефон закрыл приложение во время записи или уточнения): рабочая папка —
     * в архив разбора её скана, если его там нет; живая модель — в папку скана, если модели там нет; снимки —
     * архивом. Потом рабочие папки удаляются. Папки текущей съёмки и той, что ещё обрабатывается, не трогаются.
     */
    private void salvageLeftovers(String keepName) {
        for (String sub : new String[]{"live", "photos"}) {
            File[] l = new File(getFilesDir(), sub).listFiles();
            if (l == null) continue;
            for (File d : l) {
                String nm = d.getName();
                if (nm.equals(keepName) || nm.equals(busyName) || !d.isDirectory()) continue;
                String path = "Download/Scan3D/" + nm;
                try {
                    if (sub.equals("live")) {
                        File mf = new File(d, "live_model.ply");
                        if (mf.exists() && !inDownloads(path, nm + "_model.ply")) saveFile(path, nm + "_model.ply", mf);
                        if (!inDownloads(path, nm + "_razbor.zip")) {
                            List<Zips.Item> rz = new ArrayList<>();
                            rz.add(Zips.Item.text("scan.txt", "Scan3D съёмка " + nm + "\n"
                                    + "Архив собран после прерванного сеанса: приложение закрылось, пока шла запись или уточнение.\n"
                                    + "Описания съёмки, гироскопа и акселерометра нет — они были только в памяти.\n"));
                            for (String fn : new String[]{"live_log.txt", "trajectory.csv", "track_points.ply", "anchors_cameras.json",
                                    "refine_poses.csv", "live_model.ply"})
                                rz.add(Zips.Item.file(fn, new File(d, fn)));
                            for (String fn : new String[]{"poses.csv", "refine_log.txt", "pairs.txt"})
                                rz.add(Zips.Item.file("sfm/" + fn, new File(d, "sfm/" + fn)));
                            File[] kf = new File(d, "kf").listFiles();
                            if (kf != null) {
                                Arrays.sort(kf);
                                for (File f : kf)
                                    rz.add(f.getName().endsWith(".ppm") ? Zips.Item.frame("kf/" + f.getName(), f) : Zips.Item.file("kf/" + f.getName(), f));
                            }
                            Zips.toDownloads(this, path, nm + "_razbor.zip", rz);
                        }
                    } else {
                        File[] ph = d.listFiles((dd, n) -> n.startsWith("img_") && n.endsWith(".jpg"));
                        if (ph != null && ph.length > 0 && !inDownloads(path, nm + "_photos.zip")) {
                            Arrays.sort(ph);
                            List<Zips.Item> items = new ArrayList<>();
                            for (File f : ph) items.add(Zips.Item.file(f.getName(), f));
                            Zips.toDownloads(this, path, nm + "_photos.zip", items);
                        }
                    }
                } catch (Throwable ignored) {
                }
                deleteRec(d);
            }
        }
    }


    /** Файл с диска — в Загрузки (по кускам, без чтения целиком в память). */
    private boolean saveFile(String relPath, String name, File src) {
        return saveFileUri(relPath, name, src) != null;
    }

    /** Переписать уже сохранённый в Загрузки файл новым содержимым (тот же файл, без копии рядом). */
    private boolean rewrite(Uri u, File src) {
        try (OutputStream os = getContentResolver().openOutputStream(u, "wt"); InputStream in = new FileInputStream(src)) {
            if (os == null) throw new java.io.IOException("нет потока записи");
            byte[] buf = new byte[1 << 16];
            int r;
            while ((r = in.read(buf)) > 0) os.write(buf, 0, r);
            return true;
        } catch (Throwable t) {
            camError = "уточнённая модель не записалась: " + t;
            return false;
        }
    }

    private Uri saveFileUri(String relPath, String name, File src) {
        try {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
            v.put(MediaStore.MediaColumns.MIME_TYPE, "application/octet-stream");
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, relPath);
            Uri u = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (u == null) throw new java.io.IOException("Загрузки не приняли файл");
            try (OutputStream os = getContentResolver().openOutputStream(u); InputStream in = new FileInputStream(src)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                byte[] buf = new byte[1 << 16];
                int r;
                while ((r = in.read(buf)) > 0) os.write(buf, 0, r);
            }
            return u;
        } catch (Throwable t) {
            camError = "не сохранён " + name + ": " + t;
            return null;
        }
    }

    private static byte[] readAll(File f) {
        try (java.io.FileInputStream in = new java.io.FileInputStream(f)) {
            byte[] b = new byte[(int) f.length()];
            int off = 0;
            while (off < b.length) {
                int n = in.read(b, off, b.length - off);
                if (n < 0) break;
                off += n;
            }
            return b;
        } catch (Throwable t) {
            return null;
        }
    }

    private static boolean writePhoto(File dir, String name, byte[] img) {
        if (dir == null || img == null) return false;
        try (FileOutputStream os = new FileOutputStream(new File(dir, name))) {
            os.write(img);
            return true;
        } catch (Throwable t) {
            return false;
        }
    }

    private static void deleteRec(File f) {
        File[] l = f.listFiles();
        if (l != null) for (File c : l) deleteRec(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }

    /** Поправка фокусного по прошлой съёмке со снимками (OpenMVG уточняет его по многим снимкам); 1 — нет данных. */
    private double focalRatio() {
        float r = getSharedPreferences("calib", MODE_PRIVATE).getFloat("focal_ratio", 1f);
        return r > 0.9f && r < 1.1f ? r : 1.0;
    }

    /** Видео для слежения: 640×480, иначе ближайшее 4:3 не шире 800. */
    private static Size pickYuv(Size[] sizes) {
        Size best = null;
        for (Size s : sizes) {
            if (s.getWidth() == 640 && s.getHeight() == 480) return s;
            if ((long) s.getWidth() * 3 != (long) s.getHeight() * 4 || s.getWidth() > 800 || s.getWidth() < 320) continue;
            if (best == null || Math.abs(s.getWidth() - 640) < Math.abs(best.getWidth() - 640)) best = s;
        }
        return best != null ? best : new Size(640, 480);
    }

    /** Точки слежения поверх изображения камеры: зелёные — уже в модели, жёлтые — кандидаты. */
    static final class TrackOverlay extends View {
        private final View ref;
        private final Paint pm = new Paint(Paint.ANTI_ALIAS_FLAG), pc = new Paint(Paint.ANTI_ALIAS_FLAG);
        private volatile float[] pts;
        private int orient = 90, iw = 640, ih = 480;
        private final float r;

        TrackOverlay(Context c, View ref) {
            super(c);
            this.ref = ref;
            pm.setColor(0xFF33FF66);
            pc.setColor(0xCCFFD23C);
            r = 2.5f * c.getResources().getDisplayMetrics().density;
        }

        // Размер — ровно как у изображения камеры. Без этого простой View при высоте «по содержимому»
        // занимает всё место, и кнопки уезжают за край экрана.
        @Override
        protected void onMeasure(int ws, int hs) {
            setMeasuredDimension(ref.getMeasuredWidth(), ref.getMeasuredHeight());
        }

        void set(float[] p, int orientation, int w, int h) {
            pts = p;
            orient = orientation;
            iw = w;
            ih = h;
            invalidate();
        }

        @Override
        protected void onDraw(Canvas cv) {
            float[] p = pts;
            if (p == null) return;
            float pw = ref.getWidth(), ph = ref.getHeight();
            for (int i = 0; i + 2 < p.length; i += 3) {
                float u = p[i], v = p[i + 1], x, y;
                switch (orient) {
                    case 90: x = (ih - 1 - v) / ih * pw; y = u / iw * ph; break;
                    case 270: x = v / ih * pw; y = (iw - 1 - u) / iw * ph; break;
                    case 180: x = (iw - 1 - u) / iw * pw; y = (ih - 1 - v) / ih * ph; break;
                    default: x = u / iw * pw; y = v / ih * ph;
                }
                cv.drawCircle(x, y, r, p[i + 2] > 0.5f ? pm : pc);
            }
        }
    }

    private static String distCm(float dptr) {
        return dptr <= 0.01f ? "бесконечность" : String.format(Locale.US, "%.0f см", 100f / dptr);
    }

    private static Size pick43(Size[] sizes, int maxW) {
        Size best = null;
        for (Size s : sizes) {
            if ((long) s.getWidth() * 3 != (long) s.getHeight() * 4 || s.getWidth() > maxW) continue;
            if (best == null || s.getWidth() > best.getWidth()) best = s;
        }
        return best != null ? best : new Size(1280, 960);
    }

    /** Просмотр с заданным соотношением сторон, чтобы картинка не растягивалась. */
    static final class AspectTextureView extends TextureView {
        private int rw = 3, rh = 4;

        AspectTextureView(Context c) {
            super(c);
        }

        void setAspect(int w, int h) {
            rw = w;
            rh = h;
            requestLayout();
        }

        @Override
        protected void onMeasure(int ws, int hs) {
            int w = MeasureSpec.getSize(ws), h = MeasureSpec.getSize(hs);
            int hh = w * rh / rw;
            if (h > 0 && hh > h * 55 / 100) { // не больше 55% свободной высоты — место для подсказок и кнопок
                hh = h * 55 / 100;
                setMeasuredDimension(hh * rw / rh, hh);
            } else {
                setMeasuredDimension(w, hh);
            }
        }
    }
}
