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
import android.provider.MediaStore;
import android.util.Range;
import android.util.Size;
import android.view.HapticFeedbackConstants;
import android.view.Surface;
import android.view.TextureView;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.HashMap;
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
    private static final long STILL_WINDOW_NS = 120_000_000L; // сколько телефон должен быть спокоен перед снимком
    private static final String CAM = "0";
    private static final int REQ_CAMERA = 1;

    // ---- интерфейс
    private AspectTextureView preview;
    private CloudView live3d;          // живое облако поверх просмотра
    private LiveRecon live;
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
    private ImageReader jpeg;
    private Surface prevSurface;
    private Size jpegSize, prevSize;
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
    private volatile int shots, blurred;
    private final StringBuilder framesCsv = new StringBuilder();
    private final StringBuilder gyroCsv = new StringBuilder();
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
        live3d = new CloudView(this, true);
        live3d.setZOrderOnTop(true); // окно облака поверх изображения камеры
        android.widget.FrameLayout.LayoutParams lp3 = new android.widget.FrameLayout.LayoutParams(dp(170), dp(170),
                android.view.Gravity.TOP | android.view.Gravity.END);
        lp3.setMargins(dp(6), dp(6), dp(6), dp(6));
        box.addView(live3d, lp3);
        live3d.setVisibility(android.view.View.INVISIBLE);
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
        Button bProbe = new Button(this);
        bProbe.setText("Зонд");
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        row.addView(bStart, lp);
        row.addView(bShot, new LinearLayout.LayoutParams(lp));
        row.addView(bTorch, new LinearLayout.LayoutParams(lp));
        root.addView(row);
        LinearLayout row2 = new LinearLayout(this);
        Button bProcess = new Button(this);
        bProcess.setText("Расчёт");
        row2.addView(bProcess, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 2f));
        row2.addView(bProbe, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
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
        bProbe.setOnClickListener(v -> startActivity(new Intent(this, MainActivity.class)));

        // один поток камеры и один поток датчиков на всё время жизни экрана: закрытие и открытие камеры
        // идут строго по очереди, даже если быстро уйти с экрана и вернуться
        camThread = new HandlerThread("cap-cam");
        camThread.start();
        camH = new Handler(camThread.getLooper());
        sensThread = new HandlerThread("cap-sens");
        sensThread.start();
        sensH = new Handler(sensThread.getLooper());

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
        live3d.onResume();
        Sensor g = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        Sensor rv = sm.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (g != null) sm.registerListener(this, g, SensorManager.SENSOR_DELAY_FASTEST, sensH);
        if (rv != null) sm.registerListener(this, rv, SensorManager.SENSOR_DELAY_FASTEST, sensH);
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
            writer.execute(() -> writeMeta(path, name, 0));
        }
        sm.unregisterListener(this);
        camH.post(this::closeCamera);
        live.cancel();
        live3d.onPause();
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        camThread.quitSafely();
        sensThread.quitSafely();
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
                    Arrays.asList(new OutputConfiguration(prevSurface), new OutputConfiguration(jpeg.getSurface())),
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
        if (prevSurface != null) prevSurface.release();
        prevSurface = null;
    }

    private final CameraCaptureSession.CaptureCallback prevCb = new CameraCaptureSession.CaptureCallback() {
        @Override
        public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest rq, TotalCaptureResult r) {
            lastPrev = r;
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
        try {
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(prevSurface);
            locked(b);
            ss.setRepeatingRequest(b.build(), prevCb, camH);
        } catch (Throwable t) {
            camError = "закрепление настроек: " + t;
            return;
        }
        scanName = "scan_" + MainActivity.stamp();
        scanPath = "Download/Scan3D/" + scanName;
        live.start(scanName, fx, cx, cy);
        liveNote = "живое облако: появится после 3 снимков";
        ui.post(() -> {
            live3d.setCloud(null);
            live3d.setVisibility(android.view.View.INVISIBLE);
        });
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
        writer.execute(() -> writeMeta(path, name, 1500));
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
        inFlight = false;
        final byte[] img = c.img;
        writer.execute(() -> save(path, file, "image/jpeg", img));
        if (c.blur <= BLUR_MAX_PX) live.addImage(file, img); // живое облако — только по резким
        final boolean bad = c.blur > BLUR_MAX_PX;
        final double blur = c.blur;
        ui.post(() -> {
            preview.performHapticFeedback(bad ? HapticFeedbackConstants.REJECT : HapticFeedbackConstants.CONFIRM);
            lastShotNote = bad ? String.format(Locale.US, "снимок %d смазан (%.1f пкс) — замрите, переснимет отсюда же", idx, blur) : "";
        });
        if (bad) {
            synchronized (qLock) {
                qLast = null; // смазанный не считается: следующий снимок — с того же места, как только замрёте
            }
        }
    }

    /** Выполняется в потоке записи. */
    private void writeMeta(String path, String name, long delayMs) {
        if (delayMs > 0) {
            try {
                Thread.sleep(delayMs);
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
        final int n = shots, bl = blurred;
        String cams = "# COLMAP cameras.txt: номинальная калибровка из камеры телефона (не измерена)\n"
                + "# CAMERA_ID MODEL WIDTH HEIGHT fx fy cx cy\n"
                + String.format(Locale.US, "1 PINHOLE %d %d %.3f %.3f %.3f %.3f\n", jpegSize.getWidth(), jpegSize.getHeight(), fx, fy, cx, cy);
        String info = "Scan3D съёмка\n"
                + "телефон: " + Build.MANUFACTURER + " " + Build.MODEL + ", Android " + Build.VERSION.RELEASE + "\n"
                + "камера: " + CAM + " (основная), снимки " + jpegSize + ", стабилизатор выкл\n"
                + String.format(Locale.US, "выдержка %.2f мс, ISO %d, фокус %.3f дптр (около %s), фонарик %s\n",
                lockedExp / 1e6, lockedIso, lockedFocus, distCm(lockedFocus), torch ? "вкл" : "выкл")
                + (dark ? "ВНИМАНИЕ: света было мало, снимки темнее нормы\n" : "")
                + String.format(Locale.US, "шаг поворота %.0f°, допустимый смаз %.1f пкс\n", STEP_DEG, BLUR_MAX_PX)
                + "снимков: " + n + ", из них смазанных: " + bl + " (их можно удалить — см. frames.csv, столбец blur_px)\n"
                + "frames.csv — по снимку: время, выдержка, ISO, фокус, мотор фокуса, смаз, ориентация телефона\n"
                + "gyro.csv — все замеры гироскопа (рад/с) по тем же часам, что и снимки\n";
        save(path, "frames.csv", "application/octet-stream", frames.getBytes(StandardCharsets.UTF_8));
        save(path, "gyro.csv", "application/octet-stream", gyro.getBytes(StandardCharsets.UTF_8));
        save(path, "cameras.txt", "text/plain", cams.getBytes(StandardCharsets.UTF_8));
        save(path, "scan.txt", "text/plain", info.getBytes(StandardCharsets.UTF_8));
        ui.post(() -> lastShotNote = "Сохранено: Загрузки/Scan3D/" + name + " — снимков " + n + ", смазанных " + bl);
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
        if (inFlight || ang < STEP_DEG) {
            waitingStill = false;
            return;
        }
        // поворота достаточно — ждём, пока телефон замрёт настолько, чтобы смаз был меньше допуска
        double limit = BLUR_MAX_PX / (lockedExp * 1e-9 * fx); // рад/с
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
                s.append("\nКАК СНИМАТЬ\n"
                        + "1. Матовый предмет с рисунком, лучше на ковре.\n"
                        + "2. Предмет в центре, резко — «Старт».\n"
                        + "3. Шаг вокруг — замри — телефон дрогнул — следующий шаг.\n"
                        + "4. Два круга (сверху и сбоку), 30–40 снимков — «Стоп».\n"
                        + "5. «Расчёт» → верхняя съёмка.\n");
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
            if (!liveNote.isEmpty()) s.append('\n').append(liveNote).append('\n');
            status.setText(s);
            if (resumed) ui.postDelayed(this, 150);
        }
    };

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
