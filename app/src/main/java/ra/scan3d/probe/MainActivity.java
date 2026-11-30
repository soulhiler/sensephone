package ra.scan3d.probe;

import android.Manifest;
import android.app.Activity;
import android.content.ContentValues;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.graphics.Typeface;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.provider.MediaStore;
import android.util.Range;
import android.util.Size;
import android.view.Surface;
import android.view.View;
import android.widget.Button;
import android.app.AlertDialog;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.BufferedOutputStream;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.lang.reflect.Array;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.zip.Deflater;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/**
 * Зонд камеры и датчиков для 3D-сканирования.
 * Что делает:
 *  1) находит все камеры, включая скрытые от обычного списка (перебор номеров 0..63);
 *  2) выписывает все их характеристики, включая калибровку объектива и взаимное положение камер;
 *  3) пробует открыть каждую камеру напрямую и снять кадр (кадры — в архив снимков прогона);
 *  4) меряет реальную частоту гироскопа и акселерометра и проверяет, общие ли часы у камеры и датчиков;
 *  5) выписывает системные настройки, где упоминается камера;
 *  6) отдельной кнопкой проверяет ступени яркости фонарика.
 * Отчёт и архив снимков прогона сохраняются в Загрузки/Scan3D/probe (всё приложение хранит в Загрузки/Scan3D);
 * отчёт отправляется кнопкой «Поделиться».
 */
public class MainActivity extends Activity {

    private static final String VERSION = "0.13";
    /** Всё, что сохраняет приложение, — в Загрузки/Scan3D; зонд — в своей подпапке. */
    static final String DIR_PROBE = "Download/Scan3D/probe";
    // снимки прогона копятся в папке приложения и в конце ложатся одним архивом рядом с отчётом
    private volatile String runStamp;
    private volatile File picDir;
    private static final int REQ_CAMERA = 1;

    private TextView out;
    private ScrollView scroll;
    private final StringBuilder report = new StringBuilder();
    private HandlerThread camThread;
    private Handler camHandler;
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private volatile Uri lastReportUri;
    private volatile boolean busy;
    private final List<Long> cameraClockOffsetsMs = Collections.synchronizedList(new ArrayList<>());

    // ---------------------------------------------------------------- интерфейс

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(8);
        root.setPadding(pad, pad, pad, pad);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            v.setPadding(pad + insets.getSystemWindowInsetLeft(),
                    pad + insets.getSystemWindowInsetTop(),
                    pad + insets.getSystemWindowInsetRight(),
                    pad + insets.getSystemWindowInsetBottom());
            return insets;
        });

        TextView title = new TextView(this);
        title.setText("Scan3D зонд v" + VERSION + " — камеры и датчики");
        title.setTextSize(16);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        root.addView(title);

        LinearLayout buttons = new LinearLayout(this);
        buttons.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout buttons2 = new LinearLayout(this);
        buttons2.setOrientation(LinearLayout.HORIZONTAL);
        Button bReliable = new Button(this);
        bReliable.setText("Надёжные");
        Button bProbe = new Button(this);
        bProbe.setText("Обзор");
        Button bPair = new Button(this);
        bPair.setText("Пара (риск)");
        Button bShare = new Button(this);
        bShare.setText("Поделиться");
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        buttons.addView(bReliable, lp);
        buttons.addView(bProbe, new LinearLayout.LayoutParams(lp));
        buttons2.addView(bPair, new LinearLayout.LayoutParams(lp));
        buttons2.addView(bShare, new LinearLayout.LayoutParams(lp));
        root.addView(buttons);
        root.addView(buttons2);

        scroll = new ScrollView(this);
        out = new TextView(this);
        out.setTypeface(Typeface.MONOSPACE);
        out.setTextSize(10);
        out.setTextIsSelectable(true);
        out.setText("Порядок: сначала «Надёжные», потом «Пара (риск)». «Обзор» — по желанию, он как в v0.1.\n\n"
                + "«Надёжные» (около минуты): задержка вспышки, фокус как дальномер, снимки RAW с основной и "
                + "широкоугольной, пара снимков по очереди, ступени фонарика. Телефон неподвижно (на стол или к стене), "
                + "камерой на предмет в 30–60 см, в комнате не слишком светло. Фонарик будет мигать.\n\n"
                + "«Пара (риск)» — обе камеры одновременно. В v0.2 похожий опыт подвесил драйвер камеры до "
                + "перезагрузки; этот бережнее и сам останавливается. Запускайте последним.\n\n"
                + "Перед каждым опытом зонд проверяет, что камера открывается. Если увидите «ДРАЙВЕР КАМЕРЫ В СБОЕ» — "
                + "перезагрузите телефон.\n\n"
                + "«Поделиться» — отправить отчёт файлом (он сохраняется после каждого опыта).\n");
        scroll.addView(out);
        root.addView(scroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        setContentView(root);

        camThread = new HandlerThread("cam");
        camThread.start();
        camHandler = new Handler(camThread.getLooper());

        bProbe.setOnClickListener(v -> {
            if (busy || !hasCamera()) return;
            worker.execute(this::runProbe);
        });
        bReliable.setOnClickListener(v -> {
            if (busy || !hasCamera()) return;
            worker.execute(this::runReliable);
        });
        bPair.setOnClickListener(v -> {
            if (busy || !hasCamera()) return;
            new AlertDialog.Builder(this)
                    .setTitle("Рискованный опыт")
                    .setMessage("Обе камеры одновременно. Если драйвер камеры зависнет, камера не будет работать "
                            + "до перезагрузки телефона (в v0.2 так и вышло, после перезагрузки всё в порядке). "
                            + "Опыт сам остановится через 2 секунды без кадров. Запустить?")
                    .setPositiveButton("Запустить", (d, w) -> worker.execute(this::runPair))
                    .setNegativeButton("Отмена", null)
                    .show();
        });
        bShare.setOnClickListener(v -> share());
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQ_CAMERA && grantResults.length > 0
                && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
            worker.execute(this::runProbe);
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        // при закрытии приложения посреди теста — гасим фонарик
        try {
            torchOff(getSystemService(CameraManager.class));
        } catch (Throwable ignored) {
        }
        worker.shutdownNow();
        camThread.quitSafely();
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    private boolean hasCamera() {
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return false;
        }
        return true;
    }

    private void clearUi() {
        synchronized (report) {
            report.setLength(0);
        }
        synchronized (uiPending) {
            uiPending.setLength(0);
        }
        reportUri = null;
        newRun();
        runOnUiThread(() -> out.setText(""));
    }

    // Строки на экран копятся и выводятся пачкой 4 раза в секунду: тысячи мелких обновлений экрана
    // в v0.2 делали приложение похожим на зависшее.
    private final StringBuilder uiPending = new StringBuilder();
    private boolean uiPosted;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private static final int UI_MAX_CHARS = 60000;

    void log(String s) {
        synchronized (report) {
            report.append(s).append('\n');
        }
        synchronized (uiPending) {
            uiPending.append(s).append('\n');
            if (uiPosted) return;
            uiPosted = true;
        }
        ui.postDelayed(this::flushUi, 250);
    }

    private void flushUi() {
        String chunk;
        synchronized (uiPending) {
            chunk = uiPending.toString();
            uiPending.setLength(0);
            uiPosted = false;
        }
        if (chunk.isEmpty()) return;
        out.append(chunk);
        CharSequence t = out.getText();
        if (t.length() > UI_MAX_CHARS) {
            out.setText("…(начало — в файле отчёта)\n" + t.subSequence(t.length() - UI_MAX_CHARS / 2, t.length()));
        }
        scroll.post(() -> scroll.fullScroll(View.FOCUS_DOWN));
    }

    /** Только в файл отчёта, не на экран: длинные списки ключей. */
    void quiet(String s) {
        synchronized (report) {
            report.append(s).append('\n');
        }
    }

    void section(String name) {
        log("");
        log("################ " + name + " ################");
    }

    // ---------------------------------------------------------------- опыты v0.3

    private String now() {
        return new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
    }

    private void runReliable() {
        busy = true;
        clearUi();
        try {
            log("Scan3D зонд v" + VERSION + ", надёжные опыты, " + now());
            deviceInfo();
            new Probe3(this, camHandler).run();
            section("КОНЕЦ НАДЁЖНЫХ ОПЫТОВ");
        } catch (Throwable t) {
            log("ФАТАЛЬНАЯ ОШИБКА: " + t);
        } finally {
            torchOff(getSystemService(CameraManager.class));
            saveReport(true);
            busy = false;
        }
    }

    private void runPair() {
        busy = true;
        clearUi();
        try {
            log("Scan3D зонд v" + VERSION + ", пара камер (риск), " + now());
            deviceInfo();
            new Probe4(this, camHandler).run();
            section("КОНЕЦ ОПЫТА С ПАРОЙ");
        } catch (Throwable t) {
            log("ФАТАЛЬНАЯ ОШИБКА: " + t);
        } finally {
            saveReport(true);
            busy = false;
        }
    }

    private void newRun() {
        runStamp = stamp();
        File d = new File(getFilesDir(), "probe_pics/" + runStamp);
        //noinspection ResultOfMethodCallIgnored
        d.mkdirs();
        picDir = d;
    }

    /** Новый снимок прогона (в папке приложения; в конце прогона — в архив); поток закрывает вызывающий. */
    OutputStream openPicture(String name, String mime) throws java.io.IOException {
        if (picDir == null) newRun();
        return new FileOutputStream(new File(picDir, name));
    }

    /** Снимки прогона — одним архивом в Загрузки/Scan3D/probe (отдельные картинки засоряли бы галерею). */
    private void packPictures() {
        File d = picDir;
        picDir = null;
        if (d == null) return;
        File[] fs = d.listFiles();
        if (fs == null || fs.length == 0) {
            deleteTree(d);
            return;
        }
        Arrays.sort(fs);
        String name = "scan3d_probe_" + runStamp + "_pictures.zip";
        try {
            ContentValues cv = new ContentValues();
            cv.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
            cv.put(MediaStore.MediaColumns.MIME_TYPE, "application/zip");
            cv.put(MediaStore.MediaColumns.RELATIVE_PATH, DIR_PROBE);
            Uri uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, cv);
            if (uri == null) throw new java.io.IOException("Загрузки не приняли архив");
            try (OutputStream os = getContentResolver().openOutputStream(uri)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(os, 1 << 16));
                z.setLevel(Deflater.BEST_SPEED);
                byte[] buf = new byte[1 << 16];
                for (File f : fs) {
                    z.putNextEntry(new ZipEntry(f.getName()));
                    try (InputStream in = new FileInputStream(f)) {
                        int r;
                        while ((r = in.read(buf)) > 0) z.write(buf, 0, r);
                    }
                    z.closeEntry();
                }
                z.finish();
                z.flush();
            }
            log("Снимки прогона (" + fs.length + "): Загрузки/Scan3D/probe/" + name);
            deleteTree(d);
        } catch (Throwable t) {
            log("Архив снимков не записан: " + t + " — снимки остались в папке приложения");
        }
    }

    private static void deleteTree(File f) {
        File[] kids = f.listFiles();
        if (kids != null) for (File k : kids) deleteTree(k);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }

    boolean savePicture(String name, String mime, byte[] data) {
        try (OutputStream os = openPicture(name, mime)) {
            os.write(data);
            return true;
        } catch (Throwable t) {
            log("ошибка сохранения " + name + ": " + t);
            return false;
        }
    }

    private void runProbe() {
        busy = true;
        cameraClockOffsetsMs.clear();
        clearUi();
        try {
            log("Scan3D зонд v" + VERSION + ", обзор, " + now());
            section("УСТРОЙСТВО");
            deviceInfo();

            CameraManager cm = getSystemService(CameraManager.class);
            section("СПИСОК КАМЕР");
            String[] listedArr = cm.getCameraIdList();
            Set<String> listed = new LinkedHashSet<>(Arrays.asList(listedArr));
            log("Обычный список (getCameraIdList): " + listed);

            Set<String> found = new LinkedHashSet<>(listed);
            for (int i = 0; i < 64; i++) {
                String id = String.valueOf(i);
                try {
                    cm.getCameraCharacteristics(id);
                    found.add(id);
                } catch (Throwable ignored) {
                    // такой камеры нет или доступ закрыт
                }
            }
            for (String id : new ArrayList<>(found)) {
                try {
                    Set<String> phys = cm.getCameraCharacteristics(id).getPhysicalCameraIds();
                    found.addAll(phys);
                } catch (Throwable ignored) {
                }
            }
            List<String> hidden = new ArrayList<>();
            for (String id : found) if (!listed.contains(id)) hidden.add(id);
            log("Найдено перебором номеров 0..63 и через логические камеры: " + found);
            log("Из них СКРЫТЫЕ (нет в обычном списке): " + (hidden.isEmpty() ? "нет" : hidden.toString()));

            for (String id : found) {
                section("КАМЕРА " + id + (listed.contains(id) ? "" : "  [СКРЫТАЯ]"));
                try {
                    dumpCharacteristics(cm, id);
                } catch (Throwable t) {
                    log("Ошибка чтения характеристик: " + t);
                }
            }

            section("ОТКРЫТИЕ КАМЕР НАПРЯМУЮ И СНИМОК");
            log("Каждая камера открывается по номеру, 1.5 с работает поток кадров (автоэкспозиция), затем снимок в Галерею.");
            for (String id : found) {
                try {
                    testOpen(cm, id, false);
                } catch (Throwable t) {
                    log("[" + id + "] исключение: " + t);
                }
            }
            // проверка отдаления ниже 1x на основной камере
            for (String id : listed) {
                try {
                    CameraCharacteristics cc = cm.getCameraCharacteristics(id);
                    Integer facing = cc.get(CameraCharacteristics.LENS_FACING);
                    Range<Float> zr = Build.VERSION.SDK_INT >= 30 ? cc.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE) : null;
                    if (facing != null && facing == CameraCharacteristics.LENS_FACING_BACK && zr != null && zr.getLower() < 0.99f) {
                        log("");
                        log("[" + id + "] диапазон зума " + zr + " — пробую снимок на минимальном зуме " + zr.getLower());
                        testOpen(cm, id, true);
                    }
                } catch (Throwable t) {
                    log("[zoom] исключение: " + t);
                }
            }

            section("ДАТЧИКИ");
            sensors();

            section("ЧАСЫ КАМЕРЫ И ДАТЧИКОВ");
            clockVerdict();

            section("СИСТЕМНЫЕ СВОЙСТВА (camera / aux)");
            props();

            section("КОНЕЦ");
            saveReport(true);
        } catch (Throwable t) {
            log("ФАТАЛЬНАЯ ОШИБКА: " + t);
            saveReport(true);
        } finally {
            busy = false;
        }
    }

    private void deviceInfo() {
        log("Производитель: " + Build.MANUFACTURER + ", модель: " + Build.MODEL + ", устройство: " + Build.DEVICE
                + ", продукт: " + Build.PRODUCT + ", железо: " + Build.HARDWARE);
        if (Build.VERSION.SDK_INT >= 31) {
            log("SoC: " + Build.SOC_MANUFACTURER + " " + Build.SOC_MODEL);
        }
        log("Android " + Build.VERSION.RELEASE + " (API " + Build.VERSION.SDK_INT + "), сборка: " + Build.DISPLAY
                + ", fingerprint: " + Build.FINGERPRINT);
    }

    // ---------------------------------------------------------------- характеристики камеры

    private static final String[] CAPS = {
            "BACKWARD_COMPATIBLE", "MANUAL_SENSOR", "MANUAL_POST_PROCESSING", "RAW", "PRIVATE_REPROCESSING",
            "READ_SENSOR_SETTINGS", "BURST_CAPTURE", "YUV_REPROCESSING", "DEPTH_OUTPUT", "CONSTRAINED_HIGH_SPEED_VIDEO",
            "MOTION_TRACKING", "LOGICAL_MULTI_CAMERA", "MONOCHROME", "SECURE_IMAGE_DATA", "SYSTEM_CAMERA",
            "OFFLINE_PROCESSING", "ULTRA_HIGH_RESOLUTION_SENSOR", "REMOSAIC_REPROCESSING", "DYNAMIC_RANGE_TEN_BIT",
            "STREAM_USE_CASE", "COLOR_SPACE_PROFILES"};

    private static String name(String[] names, Integer v) {
        if (v == null) return "нет данных";
        return (v >= 0 && v < names.length) ? names[v] + "(" + v + ")" : String.valueOf(v);
    }

    private static String hwLevel(Integer v) {
        if (v == null) return "нет данных";
        switch (v) {
            case 0: return "LIMITED";
            case 1: return "FULL";
            case 2: return "LEGACY";
            case 3: return "LEVEL_3";
            case 4: return "EXTERNAL";
            default: return String.valueOf(v);
        }
    }

    private static String fmtName(int f) {
        switch (f) {
            case ImageFormat.JPEG: return "JPEG";
            case ImageFormat.YUV_420_888: return "YUV_420_888";
            case ImageFormat.RAW_SENSOR: return "RAW_SENSOR";
            case ImageFormat.RAW10: return "RAW10";
            case ImageFormat.RAW12: return "RAW12";
            case ImageFormat.RAW_PRIVATE: return "RAW_PRIVATE";
            case ImageFormat.PRIVATE: return "PRIVATE";
            case ImageFormat.DEPTH16: return "DEPTH16";
            case ImageFormat.DEPTH_POINT_CLOUD: return "DEPTH_POINT_CLOUD";
            case ImageFormat.Y8: return "Y8";
            case ImageFormat.HEIC: return "HEIC";
            case ImageFormat.NV21: return "NV21";
            case 0x36: return "YCBCR_P010";
            case 0x1005: return "JPEG_R";
            default: return String.format(Locale.US, "0x%x", f);
        }
    }

    static String fmt(Object v) {
        if (v == null) return "null";
        if (v.getClass().isArray()) {
            int n = Array.getLength(v);
            StringBuilder sb = new StringBuilder("[");
            for (int i = 0; i < n && i < 120; i++) {
                if (i > 0) sb.append(", ");
                sb.append(fmt(Array.get(v, i)));
            }
            if (n > 120) sb.append(", …всего ").append(n);
            return sb.append(']').toString();
        }
        return v.toString();
    }

    private static String cut(String s) {
        return s.length() > 900 ? s.substring(0, 900) + " …(обрезано, " + s.length() + " симв.)" : s;
    }

    private void dumpCharacteristics(CameraManager cm, String id) throws CameraAccessException {
        CameraCharacteristics cc = cm.getCameraCharacteristics(id);
        Integer facing = cc.get(CameraCharacteristics.LENS_FACING);
        log("Направление: " + (facing == null ? "?" : facing == 0 ? "ФРОНТ" : facing == 1 ? "ТЫЛ" : "ВНЕШНЯЯ"));
        log("Уровень доступа: " + hwLevel(cc.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL)));
        int[] caps = cc.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
        StringBuilder sb = new StringBuilder();
        if (caps != null) for (int c : caps) sb.append(name(CAPS, c)).append(' ');
        log("Возможности: " + sb);
        try {
            log("Физические камеры внутри (getPhysicalCameraIds): " + cc.getPhysicalCameraIds());
        } catch (Throwable t) {
            log("getPhysicalCameraIds: " + t);
        }
        log("Фокусные расстояния, мм: " + fmt(cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)));
        log("Размер матрицы, мм: " + cc.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
                + ", пикселей: " + cc.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)
                + ", рабочая область: " + cc.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE));
        log("Калибровка объектива [fx, fy, cx, cy, s]: " + fmt(cc.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)));
        log("Дисторсия [k1,k2,k3,p1,p2]: " + fmt(cc.get(CameraCharacteristics.LENS_DISTORTION)));
        log("Положение объектива, м: " + fmt(cc.get(CameraCharacteristics.LENS_POSE_TRANSLATION))
                + ", поворот (кватернион): " + fmt(cc.get(CameraCharacteristics.LENS_POSE_ROTATION))
                + ", от чего отсчёт: " + poseRef(cc.get(CameraCharacteristics.LENS_POSE_REFERENCE)));
        Integer fdc = cc.get(CameraCharacteristics.LENS_INFO_FOCUS_DISTANCE_CALIBRATION);
        log("Шкала фокуса: " + (fdc == null ? "?" : fdc == 0 ? "НЕ КАЛИБРОВАНА" : fdc == 1 ? "ПРИБЛИЗИТЕЛЬНАЯ" : "КАЛИБРОВАНА")
                + ", ближний фокус (диоптрии): " + cc.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE)
                + ", гиперфокал (диоптрии): " + cc.get(CameraCharacteristics.LENS_INFO_HYPERFOCAL_DISTANCE));
        log("Оптический стабилизатор, режимы: " + fmt(cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION))
                + " (0=выкл, 1=вкл); видеостабилизация: " + fmt(cc.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES)));
        if (Build.VERSION.SDK_INT >= 30) {
            log("Диапазон зума: " + cc.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE));
        }
        log("Вспышка есть: " + cc.get(CameraCharacteristics.FLASH_INFO_AVAILABLE));
        if (Build.VERSION.SDK_INT >= 33) {
            log("Ступени фонарика (Android 13+): максимум " + cc.get(CameraCharacteristics.FLASH_INFO_STRENGTH_MAXIMUM_LEVEL)
                    + ", по умолчанию " + cc.get(CameraCharacteristics.FLASH_INFO_STRENGTH_DEFAULT_LEVEL));
        }
        if (Build.VERSION.SDK_INT >= 35) {
            log("Ступени вспышки на кадр (Android 15+): одиночная максимум " + cc.get(CameraCharacteristics.FLASH_SINGLE_STRENGTH_MAX_LEVEL)
                    + ", фонарь максимум " + cc.get(CameraCharacteristics.FLASH_TORCH_STRENGTH_MAX_LEVEL));
        }
        Integer ts = cc.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
        log("Часы кадров: " + (ts == null ? "?" : ts == 1 ? "REALTIME (общие с датчиками)" : "UNKNOWN (не гарантированы)"));
        log("Выдержка, нс: " + cc.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE)
                + ", ISO: " + cc.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE)
                + ", макс. длительность кадра, нс: " + cc.get(CameraCharacteristics.SENSOR_INFO_MAX_FRAME_DURATION));
        log("Затвор/матрица: фильтр " + cc.get(CameraCharacteristics.SENSOR_INFO_COLOR_FILTER_ARRANGEMENT)
                + ", синхронизация кадров между камерами: " + cc.get(CameraCharacteristics.LOGICAL_MULTI_CAMERA_SENSOR_SYNC_TYPE));

        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        if (map != null) {
            for (int f : map.getOutputFormats()) {
                Size[] sizes = map.getOutputSizes(f);
                Size[] hi = null;
                try {
                    hi = map.getHighResolutionOutputSizes(f);
                } catch (Throwable ignored) {
                }
                String line = "Поток " + fmtName(f) + ": " + (sizes == null ? 0 : sizes.length) + " размеров, наибольший "
                        + (sizes == null || sizes.length == 0 ? "-" : maxSize(sizes));
                if (f == ImageFormat.RAW_SENSOR || f == ImageFormat.RAW10 || f == ImageFormat.RAW12 || f == ImageFormat.DEPTH16) {
                    line += " " + Arrays.toString(sizes);
                }
                if (hi != null && hi.length > 0) line += "; высокое разрешение (серийная съёмка): " + Arrays.toString(hi);
                log(line);
            }
        }

        log("-- все ключи характеристик, включая ключи производителя --");
        List<String> lines = new ArrayList<>();
        for (CameraCharacteristics.Key<?> k : cc.getKeys()) {
            String n = k.getName();
            if (n.equals("android.scaler.streamConfigurationMap")
                    || n.equals("android.scaler.mandatoryStreamCombinations")
                    || n.equals("android.scaler.mandatoryConcurrentStreamCombinations")
                    || n.equals("android.scaler.mandatoryMaximumResolutionStreamCombinations")
                    || n.equals("android.scaler.mandatoryTenBitOutputStreamCombinations")
                    || n.equals("android.scaler.mandatoryUseCaseStreamCombinations")
                    || n.equals("android.scaler.mandatoryPreviewStabilizationOutputStreamCombinations")) {
                continue;
            }
            Object v;
            try {
                v = cc.get(k);
            } catch (Throwable t) {
                v = "ошибка: " + t;
            }
            lines.add(n + " = " + cut(fmt(v)));
        }
        Collections.sort(lines);
        for (String l : lines) log(l);
    }

    private static String poseRef(Integer v) {
        if (v == null) return "?";
        switch (v) {
            case 0: return "основная камера";
            case 1: return "гироскоп";
            case 2: return "не определено";
            case 3: return "автомобиль";
            default: return String.valueOf(v);
        }
    }

    private static Size maxSize(Size[] sizes) {
        Size best = sizes[0];
        for (Size s : sizes) if ((long) s.getWidth() * s.getHeight() > (long) best.getWidth() * best.getHeight()) best = s;
        return best;
    }

    private static Size pickYuv(Size[] sizes) {
        // наименьший размер не меньше 640x480, иначе наибольший из имеющихся
        Size best = null;
        for (Size s : sizes) {
            if (s.getWidth() >= 640 && s.getHeight() >= 480) {
                if (best == null || (long) s.getWidth() * s.getHeight() < (long) best.getWidth() * best.getHeight()) best = s;
            }
        }
        return best != null ? best : maxSize(sizes);
    }

    // ---------------------------------------------------------------- открытие камеры и снимок

    private void testOpen(CameraManager cm, String id, boolean minZoom) throws Exception {
        final String tag = "[" + id + (minZoom ? ", мин. зум" : "") + "] ";
        CameraCharacteristics cc = cm.getCameraCharacteristics(id);
        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        if (map == null) {
            log(tag + "нет таблицы потоков — открыть нельзя");
            return;
        }
        Size[] yuvSizes = map.getOutputSizes(ImageFormat.YUV_420_888);
        Size[] jpgSizes = map.getOutputSizes(ImageFormat.JPEG);
        if (yuvSizes == null || yuvSizes.length == 0 || jpgSizes == null || jpgSizes.length == 0) {
            log(tag + "нет потоков YUV/JPEG");
            return;
        }
        Size ys = pickYuv(yuvSizes);
        Size js = maxSize(jpgSizes);

        final CountDownLatch openLatch = new CountDownLatch(1);
        final CameraDevice[] dev = new CameraDevice[1];
        final String[] openErr = new String[1];
        // если камера откроется уже после того, как мы перестали ждать, — сразу закрыть её,
        // чтобы она не осталась занятой для других приложений
        final java.util.concurrent.atomic.AtomicBoolean gaveUp = new java.util.concurrent.atomic.AtomicBoolean(false);
        long t0 = SystemClock.elapsedRealtime();
        try {
            cm.openCamera(id, new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice d) {
                    if (gaveUp.get()) {
                        d.close();
                        return;
                    }
                    dev[0] = d;
                    openLatch.countDown();
                }

                @Override
                public void onDisconnected(CameraDevice d) {
                    openErr[0] = "отключена";
                    d.close();
                    openLatch.countDown();
                }

                @Override
                public void onError(CameraDevice d, int error) {
                    openErr[0] = "ошибка " + error + " (1=занята, 2=лимит, 3=запрещена политикой, 4=сбой устройства, 5=сбой службы)";
                    d.close();
                    openLatch.countDown();
                }
            }, camHandler);
        } catch (Throwable t) {
            log(tag + "ОТКРЫТЬ НЕ ДАЛИ: " + t);
            return;
        }
        if (!openLatch.await(6, TimeUnit.SECONDS)) {
            gaveUp.set(true);
            // на случай гонки: открылась ровно в момент окончания ожидания
            if (dev[0] != null) dev[0].close();
            log(tag + "не открылась за 6 с (если откроется позже — будет сразу закрыта)");
            return;
        }
        if (dev[0] == null) {
            log(tag + "НЕ ОТКРЫЛАСЬ: " + openErr[0]);
            return;
        }
        log(tag + "ОТКРЫТА за " + (SystemClock.elapsedRealtime() - t0) + " мс; поток " + ys + ", снимок " + js);

        final CameraDevice device = dev[0];
        final ImageReader yuv = ImageReader.newInstance(ys.getWidth(), ys.getHeight(), ImageFormat.YUV_420_888, 3);
        final ImageReader jpg = ImageReader.newInstance(js.getWidth(), js.getHeight(), ImageFormat.JPEG, 2);
        final int[] frames = {0};
        final double[] meanLuma = {-1};
        yuv.setOnImageAvailableListener(r -> {
            Image im = r.acquireLatestImage();
            if (im == null) return;
            frames[0]++;
            try {
                ByteBuffer y = im.getPlanes()[0].getBuffer();
                long sum = 0;
                int n = 0;
                for (int i = 0; i < y.remaining(); i += 97) {
                    sum += (y.get(i) & 0xff);
                    n++;
                }
                if (n > 0) meanLuma[0] = (double) sum / n;
            } catch (Throwable ignored) {
            }
            im.close();
        }, camHandler);
        final byte[][] jpegBytes = new byte[1][];
        final CountDownLatch jpgLatch = new CountDownLatch(1);
        jpg.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im == null) return;
            ByteBuffer b = im.getPlanes()[0].getBuffer();
            byte[] arr = new byte[b.remaining()];
            b.get(arr);
            jpegBytes[0] = arr;
            im.close();
            jpgLatch.countDown();
        }, camHandler);

        final CountDownLatch sessLatch = new CountDownLatch(1);
        final CameraCaptureSession[] session = new CameraCaptureSession[1];
        final String[] sessErr = new String[1];
        List<Surface> outs = Arrays.asList(yuv.getSurface(), jpg.getSurface());
        try {
            //noinspection deprecation
            device.createCaptureSession(outs, new CameraCaptureSession.StateCallback() {
                @Override
                public void onConfigured(CameraCaptureSession s) {
                    session[0] = s;
                    sessLatch.countDown();
                }

                @Override
                public void onConfigureFailed(CameraCaptureSession s) {
                    sessErr[0] = "конфигурация потоков отклонена";
                    sessLatch.countDown();
                }
            }, camHandler);
            if (!sessLatch.await(6, TimeUnit.SECONDS) || session[0] == null) {
                log(tag + "сессия не создана: " + (sessErr[0] == null ? "таймаут" : sessErr[0]));
                return;
            }

            final TotalCaptureResult[] lastPreview = new TotalCaptureResult[1];
            final String[] runErr = new String[1];
            CameraCaptureSession.CaptureCallback previewCb = new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest req, TotalCaptureResult res) {
                    lastPreview[0] = res;
                }

                @Override
                public void onCaptureFailed(CameraCaptureSession s, CaptureRequest req, android.hardware.camera2.CaptureFailure f) {
                    runErr[0] = "сбой кадра, причина " + f.getReason();
                }
            };
            CaptureRequest.Builder pb = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            pb.addTarget(yuv.getSurface());
            applyCommon(pb, cc, minZoom);
            session[0].setRepeatingRequest(pb.build(), previewCb, camHandler);
            Thread.sleep(1500);
            log(tag + "поток: кадров получено " + frames[0] + ", средняя яркость " + String.format(Locale.US, "%.0f", meanLuma[0])
                    + (runErr[0] != null ? ", " + runErr[0] : ""));
            if (lastPreview[0] != null) describeResult(tag, lastPreview[0]);

            final TotalCaptureResult[] stillRes = new TotalCaptureResult[1];
            final long[] completedAt = {0};
            CaptureRequest.Builder sb = device.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            sb.addTarget(jpg.getSurface());
            applyCommon(sb, cc, minZoom);
            sb.set(CaptureRequest.JPEG_QUALITY, (byte) 92);
            int[] ois = cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION);
            boolean oisOffPossible = false;
            if (ois != null) for (int m : ois) if (m == CameraMetadataConst.OIS_OFF) oisOffPossible = true;
            if (oisOffPossible) sb.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, CameraMetadataConst.OIS_OFF);
            session[0].capture(sb.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest req, TotalCaptureResult res) {
                    completedAt[0] = SystemClock.elapsedRealtimeNanos();
                    stillRes[0] = res;
                }
            }, camHandler);
            if (!jpgLatch.await(6, TimeUnit.SECONDS) || jpegBytes[0] == null) {
                log(tag + "снимок не пришёл за 6 с");
            } else {
                String file = "cam" + id + (minZoom ? "_minzoom" : "") + "_" + stamp() + ".jpg";
                boolean ok = saveJpeg(file, jpegBytes[0]);
                log(tag + "СНИМОК " + (jpegBytes[0].length / 1024) + " КБ " + (ok ? "сохранён (в архив снимков прогона): " + file : "не сохранён"));
            }
            if (stillRes[0] != null) {
                Long ts = stillRes[0].get(CaptureResult.SENSOR_TIMESTAMP);
                if (ts != null && completedAt[0] > 0) {
                    long offMs = (completedAt[0] - ts) / 1_000_000L;
                    cameraClockOffsetsMs.add(offMs);
                    log(tag + "метка времени кадра отстаёт от системных часов (elapsedRealtime) на " + offMs + " мс");
                }
                if (oisOffPossible) {
                    log(tag + "запрошен стабилизатор ВЫКЛ, в ответе режим = " + stillRes[0].get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE));
                }
                describeResult(tag + "снимок: ", stillRes[0]);
            }
        } finally {
            try {
                if (session[0] != null) session[0].close();
            } catch (Throwable ignored) {
            }
            try {
                device.close();
            } catch (Throwable ignored) {
            }
            Thread.sleep(400);
            yuv.close();
            jpg.close();
        }
    }

    /** Константы, чтобы не зависеть от имён в разных версиях SDK. */
    static final class CameraMetadataConst {
        static final int OIS_OFF = 0;
        static final int VSTAB_OFF = 0;
        static final int AF_CONT_PICTURE = 4;
    }

    private void applyCommon(CaptureRequest.Builder b, CameraCharacteristics cc, boolean minZoom) {
        b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
        // Видеостабилизацию выключаем: на POCO X8 Pro её включение ломало сессию физической камеры.
        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CameraMetadataConst.VSTAB_OFF);
        int[] afModes = cc.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
        if (afModes != null) {
            for (int m : afModes) {
                if (m == CameraMetadataConst.AF_CONT_PICTURE) {
                    b.set(CaptureRequest.CONTROL_AF_MODE, m);
                    break;
                }
            }
        }
        if (minZoom && Build.VERSION.SDK_INT >= 30) {
            Range<Float> zr = cc.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE);
            if (zr != null) b.set(CaptureRequest.CONTROL_ZOOM_RATIO, zr.getLower());
        }
    }

    private void describeResult(String tag, CaptureResult r) {
        StringBuilder sb = new StringBuilder(tag);
        sb.append("фокусное ").append(r.get(CaptureResult.LENS_FOCAL_LENGTH)).append(" мм");
        sb.append(", фокус (диоптрии) ").append(r.get(CaptureResult.LENS_FOCUS_DISTANCE));
        sb.append(", выдержка ").append(r.get(CaptureResult.SENSOR_EXPOSURE_TIME)).append(" нс");
        sb.append(", ISO ").append(r.get(CaptureResult.SENSOR_SENSITIVITY));
        if (Build.VERSION.SDK_INT >= 29) {
            sb.append(", активная физическая камера ").append(r.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID));
        }
        if (Build.VERSION.SDK_INT >= 30) {
            sb.append(", зум ").append(r.get(CaptureResult.CONTROL_ZOOM_RATIO));
        }
        sb.append(", калибровка ").append(fmt(r.get(CaptureResult.LENS_INTRINSIC_CALIBRATION)));
        sb.append(", дисторсия ").append(fmt(r.get(CaptureResult.LENS_DISTORTION)));
        sb.append(", положение ").append(fmt(r.get(CaptureResult.LENS_POSE_TRANSLATION)));
        log(sb.toString());
    }

    // ---------------------------------------------------------------- датчики

    private static final class Stat {
        final String name;
        int n;
        long first, last;
        final List<Long> offsets = new ArrayList<>();

        Stat(String name) {
            this.name = name;
        }
    }

    private void sensors() throws InterruptedException {
        SensorManager sm = getSystemService(SensorManager.class);
        for (Sensor s : sm.getSensorList(Sensor.TYPE_ALL)) {
            String rate = s.getMinDelay() > 0 ? String.format(Locale.US, "%.0f Гц", 1e6 / s.getMinDelay()) : "по событию";
            log(s.getName() + " | " + s.getVendor() + " | " + s.getStringType() + " | макс. частота " + rate
                    + " | fifo " + s.getFifoMaxEventCount() + " | шаг " + s.getResolution() + " | предел " + s.getMaximumRange()
                    + (s.isWakeUpSensor() ? " | wake" : "") + (s.isDynamicSensor() ? " | dynamic" : ""));
        }

        int[] types = {Sensor.TYPE_ACCELEROMETER, Sensor.TYPE_GYROSCOPE, Sensor.TYPE_GYROSCOPE_UNCALIBRATED,
                Sensor.TYPE_ACCELEROMETER_UNCALIBRATED, Sensor.TYPE_MAGNETIC_FIELD};
        final Map<Integer, Stat> stats = new HashMap<>();
        HandlerThread ht = new HandlerThread("sens");
        ht.start();
        Handler h = new Handler(ht.getLooper());
        SensorEventListener l = new SensorEventListener() {
            @Override
            public void onSensorChanged(SensorEvent e) {
                Stat st = stats.get(e.sensor.getType());
                if (st == null) return;
                if (st.n == 0) st.first = e.timestamp;
                st.last = e.timestamp;
                st.n++;
                if (st.n % 25 == 0 && st.offsets.size() < 400) {
                    st.offsets.add((SystemClock.elapsedRealtimeNanos() - e.timestamp) / 1_000_000L);
                }
            }

            @Override
            public void onAccuracyChanged(Sensor sensor, int accuracy) {
            }
        };
        log("");
        log("Замер реальной частоты 4 с на самой высокой скорости (телефон лучше не трогать)…");
        for (int t : types) {
            Sensor s = sm.getDefaultSensor(t);
            if (s == null) continue;
            stats.put(t, new Stat(s.getStringType()));
            sm.registerListener(l, s, SensorManager.SENSOR_DELAY_FASTEST, h);
        }
        Thread.sleep(4000);
        sm.unregisterListener(l);
        ht.quitSafely();
        for (Stat st : stats.values()) {
            double hz = st.n > 1 ? (st.n - 1) / ((st.last - st.first) / 1e9) : 0;
            List<Long> off = new ArrayList<>(st.offsets);
            Collections.sort(off);
            String med = off.isEmpty() ? "?" : off.get(off.size() / 2) + " мс";
            log(String.format(Locale.US, "%s: %d событий, %.1f Гц; отставание меток от системных часов (медиана): %s",
                    st.name, st.n, hz, med));
        }
        sensorOffsetMedianMs = medianOf(stats.get(Sensor.TYPE_GYROSCOPE));
    }

    private volatile Long sensorOffsetMedianMs;

    private static Long medianOf(Stat st) {
        if (st == null || st.offsets.isEmpty()) return null;
        List<Long> off = new ArrayList<>(st.offsets);
        Collections.sort(off);
        return off.get(off.size() / 2);
    }

    private void clockVerdict() {
        List<Long> cam = new ArrayList<>(cameraClockOffsetsMs);
        log("Отставание меток кадров от системных часов, мс: " + cam);
        log("Отставание меток гироскопа от системных часов (медиана), мс: " + sensorOffsetMedianMs);
        boolean camOk = !cam.isEmpty();
        for (long v : cam) if (v < -50 || v > 1500) camOk = false;
        boolean gyroOk = sensorOffsetMedianMs != null && sensorOffsetMedianMs > -50 && sensorOffsetMedianMs < 500;
        if (camOk && gyroOk) {
            log("ВЫВОД: метки кадров и гироскопа идут по одним часам (расхождение — только задержка доставки). "
                    + "Склейка видео с датчиками движения возможна.");
        } else {
            log("ВЫВОД: общие часы НЕ подтверждены — нужна синхронизация по движению (сравнение вращения по кадрам и по гироскопу).");
        }
    }

    // ---------------------------------------------------------------- системные свойства

    private void props() {
        try {
            Process p = Runtime.getRuntime().exec(new String[]{"/system/bin/getprop"});
            BufferedReader br = new BufferedReader(new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8));
            String line;
            int total = 0, shown = 0;
            while ((line = br.readLine()) != null) {
                total++;
                String low = line.toLowerCase(Locale.US);
                if ((low.contains("camera") || low.contains("aux") || low.contains("cam.") || low.contains("privapp"))
                        && shown < 400) {
                    log(line);
                    shown++;
                }
            }
            p.waitFor(3, TimeUnit.SECONDS);
            log("(всего свойств доступно приложению: " + total + ", показано по теме: " + shown + ")");
        } catch (Throwable t) {
            log("getprop недоступен: " + t);
        }
    }

    // ---------------------------------------------------------------- фонарик

    private volatile String torchOnId;

    /** Ступени яркости фонарика (камера должна быть закрыта). Фонарик гаснет при любом исходе. */
    void torchLevels() throws Exception {
        CameraManager cm = getSystemService(CameraManager.class);
        try {
            String flashId = null;
            for (String id : cm.getCameraIdList()) {
                Boolean f = cm.getCameraCharacteristics(id).get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
                if (f != null && f) {
                    flashId = id;
                    break;
                }
            }
            if (flashId == null) {
                log("Камеры со вспышкой в списке нет");
                return;
            }
            CameraCharacteristics cc = cm.getCameraCharacteristics(flashId);
            int max = 1;
            if (Build.VERSION.SDK_INT >= 33) {
                Integer m = cc.get(CameraCharacteristics.FLASH_INFO_STRENGTH_MAXIMUM_LEVEL);
                if (m != null) max = m;
                log("Камера " + flashId + ": ступеней фонарика " + max + ", по умолчанию "
                        + cc.get(CameraCharacteristics.FLASH_INFO_STRENGTH_DEFAULT_LEVEL));
            }
            torchOnId = flashId;
            if (Build.VERSION.SDK_INT >= 33 && max > 1) {
                int step = Math.max(1, max / 8);
                for (int lvl = 1; lvl <= max; lvl += step) {
                    cm.turnOnTorchWithStrengthLevel(flashId, lvl);
                    Thread.sleep(500);
                    log("запрошена ступень " + lvl + ", система сообщает " + cm.getTorchStrengthLevel(flashId));
                }
                cm.turnOnTorchWithStrengthLevel(flashId, max);
                Thread.sleep(500);
                log("запрошена максимальная ступень " + max + ", система сообщает " + cm.getTorchStrengthLevel(flashId));
            } else {
                log("Ступеней нет — только вкл/выкл. Включаю на 1 с.");
                cm.setTorchMode(flashId, true);
                Thread.sleep(1000);
            }
        } finally {
            torchOff(cm);
        }
    }

    private void torchOff(CameraManager cm) {
        String id = torchOnId;
        if (id == null) return;
        try {
            cm.setTorchMode(id, false);
            log("Фонарик выключен.");
        } catch (Throwable t) {
            log("Не удалось выключить фонарик: " + t + " — выключите его в шторке уведомлений.");
        }
        torchOnId = null;
    }

    // ---------------------------------------------------------------- сохранение и отправка

    static String stamp() {
        return new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
    }

    private boolean saveJpeg(String name, byte[] data) {
        return savePicture(name, "image/jpeg", data);
    }

    private volatile Uri reportUri;

    /** Один файл на прогон: первый вызов создаёт, следующие перезаписывают. announce — сообщить на экране. */
    void saveReport(boolean announce) {
        if (announce) packPictures(); // конец прогона — снимки одним архивом рядом с отчётом
        try {
            String text;
            synchronized (report) {
                text = report.toString();
            }
            Uri uri = reportUri;
            if (uri == null) {
                ContentValues cv = new ContentValues();
                cv.put(MediaStore.MediaColumns.DISPLAY_NAME, "scan3d_probe_" + (runStamp != null ? runStamp : stamp()) + ".txt");
                cv.put(MediaStore.MediaColumns.MIME_TYPE, "text/plain");
                cv.put(MediaStore.MediaColumns.RELATIVE_PATH, DIR_PROBE);
                uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, cv);
                if (uri == null) {
                    log("Загрузки не приняли файл отчёта");
                    return;
                }
                reportUri = uri;
            }
            try (OutputStream os = getContentResolver().openOutputStream(uri, "wt")) {
                if (os != null) os.write(text.getBytes(StandardCharsets.UTF_8));
            }
            lastReportUri = uri;
            if (announce) log("Отчёт сохранён: Загрузки/Scan3D/probe. Кнопка «Поделиться» отправит его файлом.");
        } catch (Throwable t) {
            log("ошибка сохранения отчёта: " + t);
        }
    }

    private void share() {
        Uri uri = lastReportUri;
        if (uri == null) {
            out.append("\nСначала запустите опыт — отчёта ещё нет.\n");
            return;
        }
        Intent i = new Intent(Intent.ACTION_SEND);
        i.setType("text/plain");
        i.putExtra(Intent.EXTRA_STREAM, uri);
        i.putExtra(Intent.EXTRA_SUBJECT, "Scan3D зонд — отчёт");
        i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
        startActivity(Intent.createChooser(i, "Отправить отчёт"));
    }
}
