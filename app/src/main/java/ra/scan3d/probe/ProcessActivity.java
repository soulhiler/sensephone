package ra.scan3d.probe;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.PendingIntent;
import android.content.ContentUris;
import android.content.ContentValues;
import android.database.Cursor;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Typeface;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.provider.MediaStore;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.zip.Deflater;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;
import java.util.zip.ZipOutputStream;

/**
 * Расчёт на телефоне, шаг 1: где стояла камера при каждом снимке и редкое облако точек.
 * Считают программы OpenMVG, собранные под процессор телефона и вложенные в приложение
 * (лежат в папке библиотек как libomvg_*.so). Результат — в папке съёмки, подпапка sfm/.
 */
public class ProcessActivity extends Activity {

    private static final int WORK_WIDTH = 2000;   // снимки уменьшаются до этой ширины — быстрее и хватает для положений камеры
    // смазанные по гироскопу снимки в расчёт не идут; смаз — в пикселях полного снимка 4624,
    // после уменьшения до 1600 это ~1,5 пкс — на столько особые точки ещё находятся
    private static final double BLUR_MAX_PX = 4.5;
    private static final int MIN_SHOTS = 5;

    private LinearLayout list;
    private TextView out;
    private ScrollView scroll;
    private Button bStop;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private volatile boolean busy, stopRequested;
    private volatile Process current;
    private final StringBuilder log = new StringBuilder();
    private final StringBuilder uiPending = new StringBuilder();
    private boolean uiPosted;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(8);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            v.setPadding(pad + insets.getSystemWindowInsetLeft(), pad + insets.getSystemWindowInsetTop(),
                    pad + insets.getSystemWindowInsetRight(), pad + insets.getSystemWindowInsetBottom());
            return insets;
        });
        TextView title = new TextView(this);
        title.setText("Расчёт на телефоне: положения камеры и облако точек");
        title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setTextSize(15);
        root.addView(title);
        TextView hint = new TextView(this);
        hint.setText("Нажмите на съёмку (сверху — последняя). Во время расчёта не уходите с этого экрана — телефон будет тёплым.");
        hint.setTextSize(12);
        root.addView(hint);
        Button bClean = new Button(this);
        bClean.setAllCaps(false);
        bClean.setText("Навести порядок: всё в Загрузки/Scan3D, снимки — архивами");
        bClean.setOnClickListener(v -> askCleanGallery());
        root.addView(bClean);

        ScrollView listScroll = new ScrollView(this);
        list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        listScroll.addView(list);
        root.addView(listScroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(170)));

        bStop = new Button(this);
        bStop.setText("Остановить расчёт");
        bStop.setEnabled(false);
        bStop.setOnClickListener(v -> {
            stopRequested = true;
            Process p = current;
            if (p != null) p.destroy();
        });
        root.addView(bStop);

        scroll = new ScrollView(this);
        out = new TextView(this);
        out.setTypeface(Typeface.MONOSPACE);
        out.setTextSize(10);
        out.setTextIsSelectable(true);
        scroll.addView(out);
        root.addView(scroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        setContentView(root);

        if (!new File(bin("SfM")).exists()) {
            log("В этой сборке нет программ расчёта (OpenMVG). Они появятся в следующей сборке.");
        }
        loadScans();
    }

    @Override
    protected void onDestroy() {
        stopRequested = true;
        Process p = current;
        if (p != null) p.destroy();
        worker.shutdownNow();
        super.onDestroy();
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    // ================================================================ список съёмок

    private void loadScans() {
        list.removeAllViews();
        List<String> scans = new ArrayList<>();
        // сканы со снимками: снимки одним архивом (…_photos.zip, с 0.19 вместе с frames.csv) или frames.csv рядом (раньше)
        String[] proj = {MediaStore.MediaColumns.RELATIVE_PATH};
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ? AND (" + MediaStore.MediaColumns.DISPLAY_NAME + " LIKE ? || '%' OR "
                        + MediaStore.MediaColumns.DISPLAY_NAME + " LIKE '%photos.zip')",
                new String[]{"Download/Scan3D/%", "frames.csv"},
                MediaStore.MediaColumns.DATE_ADDED + " DESC")) {
            while (c != null && c.moveToNext()) {
                String[] parts = c.getString(0).split("/");
                if (parts.length != 3 || parts[2].equals("probe")) continue;
                String name = parts[2];
                if (!scans.contains(name)) scans.add(name);
            }
        } catch (Throwable t) {
            log("Не смог прочитать список съёмок: " + t);
        }
        if (scans.isEmpty()) {
            TextView t = new TextView(this);
            t.setText("Съёмок пока нет (или они сделаны до переустановки приложения — к таким у приложения нет доступа).");
            list.addView(t);
            return;
        }
        for (String s : scans) {
            Button b = new Button(this);
            b.setAllCaps(false);
            int[] cnt = countShots(s);
            b.setText(ScansActivity.title(s) + "  —  снимков " + cnt[0] + ", резких " + cnt[1] + (cnt[1] < MIN_SHOTS ? "  (мало)" : ""));
            b.setOnClickListener(v -> {
                if (busy) return;
                busy = true;
                stopRequested = false;
                bStop.setEnabled(true);
                synchronized (log) {
                    log.setLength(0);
                }
                out.setText("");
                worker.execute(() -> {
                    try {
                        process(s);
                    } catch (Throwable t) {
                        log("ОШИБКА: " + t);
                    } finally {
                        busy = false;
                        ui.post(() -> bStop.setEnabled(false));
                    }
                });
            });
            list.addView(b);
        }
    }

    /** {всего снимков, резких} по frames.csv съёмки. */
    private int[] countShots(String scan) {
        int all = 0, sharp = 0;
        try {
            Map<String, Uri> files = listFiles("Download/Scan3D/" + scan + "/");
            for (String line : framesText(files).split("\n")) {
                String[] f = line.split(",");
                if (f.length < 10 || f[0].equals("idx")) continue;
                all++;
                try {
                    if (Double.parseDouble(f[9]) <= BLUR_MAX_PX) sharp++;
                } catch (NumberFormatException e) {
                    sharp++;
                }
            }
        } catch (Throwable ignored) {
        }
        return new int[]{all, sharp};
    }

    // ================================================================ расчёт

    private String bin(String tool) {
        return getApplicationInfo().nativeLibraryDir + "/libomvg_" + tool + ".so";
    }

    private void process(String scan) throws Exception {
        long t0 = SystemClock.elapsedRealtime();
        log("Съёмка " + scan);
        if (!new File(bin("SfM")).exists()) {
            log("Нет программ расчёта в этой сборке приложения.");
            return;
        }
        String rel = "Download/Scan3D/" + scan + "/";
        Map<String, Uri> files = listFiles(rel);
        // с 0.16 снимки лежат одним архивом photos.zip — распаковать во временную папку
        File unz = new File(getFilesDir(), "unzip/" + scan);
        deleteTree(unz);
        Map<String, File> zipped = new HashMap<>();
        Uri photosZip = photosZip(files);
        if (photosZip != null) {
            log("Распаковываю снимки…");
            if (!unz.mkdirs()) throw new Exception("не создал папку для снимков");
            try (ZipInputStream z = new ZipInputStream(new BufferedInputStream(
                    getContentResolver().openInputStream(photosZip), 1 << 16))) {
                ZipEntry e;
                byte[] buf = new byte[1 << 16];
                while ((e = z.getNextEntry()) != null) {
                    String n = new File(e.getName()).getName(); // только имя: пути из архива не используем
                    if (e.isDirectory() || !(n.startsWith("img_") || n.equals("frames.csv") || n.equals("cameras.txt"))) continue;
                    File o = new File(unz, n);
                    try (OutputStream os = new FileOutputStream(o)) {
                        int k;
                        while ((k = z.read(buf)) > 0) os.write(buf, 0, k);
                    }
                    zipped.put(n, o);
                }
            }
        }

        // 1. какие снимки резкие (frames.csv) и номинальная калибровка (cameras.txt)
        // кадры и их смаз; берутся резкие, а если резких мало — самые резкие из остальных (до 12 пкс)
        List<String> names = new ArrayList<>();
        List<Double> blurs = new ArrayList<>();
        String frames = files.containsKey("frames.csv") ? readText(files.get("frames.csv"))
                : zipped.containsKey("frames.csv") ? readFile(zipped.get("frames.csv")) : "";
        for (String line : frames.split("\n")) {
            String[] f = line.split(",");
            if (f.length < 10 || f[0].equals("idx") || (!files.containsKey(f[1]) && !zipped.containsKey(f[1]))) continue;
            double blur;
            try {
                blur = Double.parseDouble(f[9]);
            } catch (NumberFormatException e) {
                blur = 0;
            }
            names.add(f[1]);
            blurs.add(blur);
        }
        Integer[] order = new Integer[names.size()];
        for (int i = 0; i < order.length; i++) order[i] = i;
        java.util.Arrays.sort(order, (x, y) -> Double.compare(blurs.get(x), blurs.get(y)));
        int sharpCount = 0;
        for (double bl : blurs) if (bl <= BLUR_MAX_PX) sharpCount++;
        int want = Math.max(sharpCount, Math.max(MIN_SHOTS, (int) Math.ceil(names.size() * 0.6)));
        java.util.Set<Integer> chosen = new java.util.TreeSet<>(); // по порядку съёмки
        for (int i = 0; i < order.length && chosen.size() < want; i++) {
            if (blurs.get(order[i]) <= 12.0) chosen.add(order[i]);
        }
        List<String> keep = new ArrayList<>();
        for (int i : chosen) keep.add(names.get(i));
        int dropped = names.size() - keep.size();
        if (keep.size() > sharpCount) {
            log("Резких (смаз до " + BLUR_MAX_PX + " пкс) только " + sharpCount + " — добавляю самые резкие из остальных.");
        }
        double fx = 3356.56, cx = 2312, cy = 1736, fullW = 4624;
        String cams = files.containsKey("cameras.txt") ? readText(files.get("cameras.txt"))
                : zipped.containsKey("cameras.txt") ? readFile(zipped.get("cameras.txt")) : "";
        for (String line : cams.split("\n")) {
            String[] f = line.trim().split("\\s+");
            if (f.length >= 8 && f[0].equals("1") && f[1].equals("PINHOLE")) {
                fullW = Double.parseDouble(f[2]);
                fx = Double.parseDouble(f[4]);
                cx = Double.parseDouble(f[6]);
                cy = Double.parseDouble(f[7]);
            }
        }
        log("Беру снимков: " + keep.size() + " из " + names.size() + ", отброшено самых смазанных: " + dropped);
        if (keep.size() < MIN_SHOTS) {
            log("");
            log("Мало резких снимков: " + keep.size() + ". Для расчёта нужно хотя бы " + MIN_SHOTS + ", для хорошей модели — 30–40.");
            log("Переснимите: «Старт», обойти предмет по кругу, замирая после каждого шага, пока телефон не дрогнет; потом «Стоп».");
            return;
        }

        // 2. рабочая папка и уменьшенные копии снимков
        File work = new File(getFilesDir(), "work/" + scan);
        deleteTree(work);
        File images = new File(work, "images");
        if (!images.mkdirs()) throw new Exception("не создал рабочую папку");
        step("1/6 уменьшаю снимки до ширины " + WORK_WIDTH);
        int done = 0;
        int wOut = WORK_WIDTH, hOut = 0;
        for (String name : keep) {
            if (stopRequested) return;
            BitmapFactory.Options o = new BitmapFactory.Options();
            o.inSampleSize = 2;
            Bitmap bm;
            try (InputStream is = zipped.containsKey(name) ? new FileInputStream(zipped.get(name))
                    : getContentResolver().openInputStream(files.get(name))) {
                bm = BitmapFactory.decodeStream(is, null, o);
            }
            if (bm == null) {
                log("  не прочитался " + name);
                continue;
            }
            hOut = Math.round((float) WORK_WIDTH * bm.getHeight() / bm.getWidth());
            Bitmap sc = Bitmap.createScaledBitmap(bm, wOut, hOut, true);
            if (sc != bm) bm.recycle();
            try (OutputStream os = new FileOutputStream(new File(images, name))) {
                sc.compress(Bitmap.CompressFormat.JPEG, 95, os);
            }
            sc.recycle();
            if (++done % 10 == 0) log("  " + done + " из " + keep.size());
        }
        deleteTree(unz); // уменьшенные копии уже в рабочей папке
        double s = WORK_WIDTH / fullW;
        String k = String.format(Locale.US, "%.3f;0;%.3f;0;%.3f;%.3f;0;0;1", fx * s, cx * s, fx * s, cy * s);
        log(String.format(Locale.US, "  готово: %d снимков %dx%d, начальная калибровка f=%.1f пкс", done, wOut, hOut, fx * s));

        // 3. OpenMVG по шагам
        File m = new File(work, "matches");
        File r = new File(work, "reconstruction");
        String pairMode = done <= 150 ? "EXHAUSTIVE" : "CONTIGUOUS";
        step("2/6 описание снимков и камеры");
        if (!run(work, "SfMInit_ImageListing", "-i", images.getPath(), "-o", m.getPath(), "-k", k, "-c", "3", "-g", "1")) return;
        step("3/6 особые точки на снимках (SIFT)");
        if (!run(work, "ComputeFeatures", "-i", m + "/sfm_data.json", "-o", m.getPath(), "-m", "SIFT", "-p", "HIGH")) return;
        step("4/6 сопоставление снимков (" + (pairMode.equals("EXHAUSTIVE") ? "все пары" : "соседние") + ")");
        if (!run(work, "PairGenerator", "-i", m + "/sfm_data.json", "-o", m + "/pairs.bin", "-m", pairMode, "-c", "30")) return;
        if (!run(work, "ComputeMatches", "-i", m + "/sfm_data.json", "-p", m + "/pairs.bin", "-o", m + "/matches.putative.bin")) return;
        if (!run(work, "GeometricFilter", "-i", m + "/sfm_data.json", "-m", m + "/matches.putative.bin", "-g", "f", "-r", "1", "-o", m + "/matches.f.bin")) return;
        step("5/6 положения камеры и точки");
        if (!run(work, "SfM", "-s", "INCREMENTAL", "-i", m + "/sfm_data.json", "-m", m.getPath(), "-M", "matches.f.bin", "-o", r.getPath())) return;
        step("6/6 облако точек в цвете");
        run(work, "ComputeSfM_DataColor", "-i", r + "/sfm_data.bin", "-o", r + "/cloud_and_poses.ply");
        run(work, "ConvertSfM_DataFormat", "-i", r + "/sfm_data.bin", "-o", r + "/cameras.json", "-V", "-I", "-E");

        // 4. итог
        String summary = summarize(r, done, t0);
        log("");
        log(summary);
        String logText;
        synchronized (log) {
            logText = log.toString();
        }
        // итог — одним архивом в папке скана: облако с положениями камеры, расчёт, итог, журнал
        List<Zips.Item> res = new ArrayList<>();
        res.add(Zips.Item.file("cloud_and_poses.ply", new File(r, "cloud_and_poses.ply")));
        res.add(Zips.Item.file("sfm_data.bin", new File(r, "sfm_data.bin")));
        res.add(Zips.Item.file("cameras.json", new File(r, "cameras.json")));
        res.add(Zips.Item.text("summary.txt", summary));
        res.add(Zips.Item.text("log.txt", logText));
        String ze = Zips.toDownloads(this, rel.replaceAll("/+$", ""), scan + "_raschet.zip", res);
        log(ze == null ? "Сохранено: Загрузки/Scan3D/" + scan + "/" + scan + "_raschet.zip — облако точек, положения камеры, журнал"
                : "не сохранён итог: " + ze);
        final File ply = new File(r, "cloud_and_poses.ply");
        if (ply.exists()) {
            ui.post(() -> {
                Button bv = new Button(this);
                bv.setText("Показать облако точек");
                bv.setOnClickListener(v -> startActivity(new android.content.Intent(this, PointCloudActivity.class)
                        .putExtra(PointCloudActivity.EXTRA_PLY, ply.getPath())));
                list.addView(bv, 0);
            });
        }
    }

    private String summarize(File r, int images, long t0) {
        StringBuilder sb = new StringBuilder("ИТОГ\n");
        try {
            JSONObject j = new JSONObject(readFile(new File(r, "cameras.json")));
            int views = j.getJSONArray("views").length();
            int poses = j.getJSONArray("extrinsics").length();
            sb.append(String.format(Locale.US, "Сошлось снимков: %d из %d\n", poses, views));
            String intr = j.getJSONArray("intrinsics").getJSONObject(0).toString();
            Double f = CamKit.firstNumber(intr.replaceAll(".*\"focal_length\":", ""));
            if (f != null) sb.append(String.format(Locale.US, "Фокусное после уточнения: %.1f пкс\n", f));
        } catch (Throwable t) {
            sb.append("Положения камер не прочитались: ").append(t.getMessage()).append('\n');
        }
        try (BufferedReader br = new BufferedReader(new InputStreamReader(new FileInputStream(new File(r, "cloud_and_poses.ply")), StandardCharsets.US_ASCII))) {
            String line;
            while ((line = br.readLine()) != null && !line.startsWith("end_header")) {
                if (line.startsWith("element vertex")) sb.append("Точек в облаке (вместе с положениями камер): ").append(line.substring(15).trim()).append('\n');
            }
        } catch (Throwable ignored) {
        }
        sb.append(String.format(Locale.US, "Время расчёта: %.1f мин\n", (SystemClock.elapsedRealtime() - t0) / 60000.0));
        return sb.toString();
    }

    /** Запуск одной программы OpenMVG; вывод — в журнал. */
    private boolean run(File dir, String tool, String... args) throws Exception {
        if (stopRequested) {
            log("Остановлено.");
            return false;
        }
        List<String> cmd = new ArrayList<>();
        cmd.add(bin(tool));
        for (String a : args) cmd.add(a);
        ProcessBuilder pb = new ProcessBuilder(cmd).directory(dir).redirectErrorStream(true);
        pb.environment().put("TMPDIR", getCacheDir().getPath());
        // libomp.so (параллельный счёт на всех ядрах) лежит рядом с программами
        pb.environment().put("LD_LIBRARY_PATH", getApplicationInfo().nativeLibraryDir);
        long t = SystemClock.elapsedRealtime();
        Process p = pb.start();
        current = p;
        StringBuilder line = new StringBuilder();
        try (InputStream is = new java.io.BufferedInputStream(p.getInputStream())) {
            int ch;
            while ((ch = is.read()) != -1) {
                if (ch == '\n' || ch == '\r') {
                    if (line.length() > 0) {
                        String sline = line.toString();
                        // полосы прогресса из звёздочек в журнал не пишем
                        if (!sline.matches("[\\s*|0-9%-]*")) log("  " + sline);
                        line.setLength(0);
                    }
                } else if (line.length() < 400) {
                    line.append((char) ch);
                }
            }
        }
        int code = p.waitFor();
        current = null;
        log(String.format(Locale.US, "  [%s: код %d, %.0f с]", tool, code, (SystemClock.elapsedRealtime() - t) / 1000.0));
        if (code != 0) {
            log(stopRequested ? "Остановлено." : "Шаг не удался — расчёт остановлен. Журнал выше.");
            return false;
        }
        return true;
    }

    private void step(String s) {
        log("");
        log("== " + s);
    }

    // ================================================================ уборка галереи

    private static final int REQ_DELETE = 41;

    private void askCleanGallery() {
        if (busy) return;
        new AlertDialog.Builder(this)
                .setTitle("Навести порядок")
                .setMessage("1. Снимки старых съёмок (img_….jpg) и кадры живой модели (папка live_kf) — в архивы "
                        + "photos.zip и live_kf.zip в тех же папках Загрузки/Scan3D.\n"
                        + "2. Снимки зонда из Картинки/Scan3DProbe — в архив, отчёты зонда из Загрузки/Scan3DProbe — "
                        + "в Загрузки/Scan3D/probe.\n"
                        + "Отдельные файлы удаляются только после удачной записи архива или копии. Модели, журналы и "
                        + "описания съёмок не трогаются; «Расчёт» читает снимки из архива. Если какие-то файлы созданы "
                        + "прежней установкой приложения, система отдельно спросит разрешение их удалить.")
                .setPositiveButton("Убрать", (d, w) -> {
                    busy = true;
                    synchronized (log) {
                        log.setLength(0);
                    }
                    out.setText("");
                    worker.execute(() -> {
                        try {
                            cleanGallery();
                        } catch (Throwable t) {
                            log("ОШИБКА: " + t);
                        } finally {
                            busy = false;
                            ui.post(this::loadScans);
                        }
                    });
                })
                .setNegativeButton("Отмена", null)
                .show();
    }

    /** Отдельные снимки и кадры съёмок — в архивы; отдельные файлы удаляются только после удачной записи архива. */
    private void cleanGallery() {
        Map<String, List<String>> names = new LinkedHashMap<>();
        Map<String, List<Uri>> uris = new LinkedHashMap<>();
        java.util.Set<String> have = new java.util.HashSet<>(); // уже есть архивы: rel + имя
        String[] proj = {MediaStore.MediaColumns._ID, MediaStore.MediaColumns.DISPLAY_NAME, MediaStore.MediaColumns.RELATIVE_PATH};
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?", new String[]{"Download/Scan3D/%"},
                MediaStore.MediaColumns.DISPLAY_NAME)) {
            while (c != null && c.moveToNext()) {
                String name = c.getString(1), rel = c.getString(2);
                if (name == null || rel == null) continue;
                if (!rel.endsWith("/")) rel += "/";
                Uri u = ContentUris.withAppendedId(MediaStore.Downloads.EXTERNAL_CONTENT_URI, c.getLong(0));
                String key;
                if (rel.endsWith("/live_kf/")) key = rel.substring(0, rel.length() - "live_kf/".length()) + "|live_kf.zip";
                else if (name.matches("img_\\d+\\.jpg")) key = rel + "|photos.zip";
                else {
                    if (name.equals("photos.zip") || name.equals("live_kf.zip")) have.add(rel + "|" + name);
                    continue;
                }
                names.computeIfAbsent(key, x -> new ArrayList<>()).add(name);
                uris.computeIfAbsent(key, x -> new ArrayList<>()).add(u);
            }
        }
        if (names.isEmpty()) log("Отдельных снимков и кадров съёмок нет.");
        List<Uri> del = new ArrayList<>();
        int packs = 0, files = 0;
        for (String key : names.keySet()) {
            String rel = key.substring(0, key.indexOf('|')), zipName = key.substring(key.indexOf('|') + 1);
            String scan = rel.replaceAll("/+$", "");
            scan = scan.substring(scan.lastIndexOf('/') + 1);
            if (have.contains(key)) {
                log(scan + ": " + zipName + " уже есть — эту папку не трогаю");
                continue;
            }
            List<String> n = names.get(key);
            List<Uri> u = uris.get(key);
            log(scan + ": " + n.size() + " файлов → " + zipName + "…");
            if (!zipUris(rel, zipName, n, u, zipName.equals("live_kf.zip"))) continue;
            packs++;
            files += n.size();
            del.addAll(u);
        }
        moveOldProbe(del);
        // удалить отдельные файлы: свои — сразу, чужие (от прежней установки) — с разрешения
        List<Uri> ask = new ArrayList<>();
        int gone = 0;
        for (Uri u : del) {
            try {
                if (getContentResolver().delete(u, null, null) > 0) gone++;
            } catch (SecurityException e) {
                ask.add(u);
            }
        }
        log(String.format(Locale.US, "Готово: архивов %d, файлов в них %d, удалено отдельных %d.", packs, files, gone));
        if (!ask.isEmpty() && Build.VERSION.SDK_INT >= 30) {
            log("Ещё " + ask.size() + " файлов создала прежняя установка приложения — система спросит разрешение их удалить.");
            PendingIntent pi = MediaStore.createDeleteRequest(getContentResolver(), ask);
            ui.post(() -> {
                try {
                    startIntentSenderForResult(pi.getIntentSender(), REQ_DELETE, null, 0, 0, 0);
                } catch (Throwable t) {
                    log("Не смог спросить разрешение: " + t);
                }
            });
        }
    }

    @Override
    protected void onActivityResult(int req, int res, android.content.Intent data) {
        super.onActivityResult(req, res, data);
        if (req == REQ_DELETE) {
            log(res == RESULT_OK ? "Оставшиеся отдельные файлы удалены." : "Удаление оставшихся файлов отменено — они в архивах и так есть.");
            loadScans();
        }
    }

    /** Зонд прежних версий: снимки из Картинки/Scan3DProbe — в архив, отчёты из Загрузки/Scan3DProbe — копией
     *  в Загрузки/Scan3D/probe. Исходники добавляются в del только после удачной записи. */
    private void moveOldProbe(List<Uri> del) {
        List<String> pn = new ArrayList<>();
        List<Uri> pu = new ArrayList<>();
        String[] proj = {MediaStore.MediaColumns._ID, MediaStore.MediaColumns.DISPLAY_NAME};
        try (Cursor c = getContentResolver().query(MediaStore.Images.Media.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?", new String[]{"Pictures/Scan3DProbe%"},
                MediaStore.MediaColumns.DISPLAY_NAME)) {
            while (c != null && c.moveToNext()) {
                pn.add(c.getString(1));
                pu.add(ContentUris.withAppendedId(MediaStore.Images.Media.EXTERNAL_CONTENT_URI, c.getLong(0)));
            }
        } catch (Throwable t) {
            log("снимки зонда не прочитались: " + t);
        }
        if (!pn.isEmpty()) {
            String zn = "old_probe_pictures_" + MainActivity.stamp() + ".zip";
            log("зонд: снимков " + pn.size() + " → " + zn + "…");
            if (zipUris(MainActivity.DIR_PROBE + "/", zn, pn, pu, true)) del.addAll(pu);
        }
        int moved = 0;
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?", new String[]{"Download/Scan3DProbe%"}, null)) {
            while (c != null && c.moveToNext()) {
                String n = c.getString(1);
                Uri u = ContentUris.withAppendedId(MediaStore.Downloads.EXTERNAL_CONTENT_URI, c.getLong(0));
                try (InputStream in = getContentResolver().openInputStream(u)) {
                    if (in == null) continue;
                    if (!saveBytes(MainActivity.DIR_PROBE + "/", n, readAll(in))) continue;
                    del.add(u);
                    moved++;
                } catch (Throwable t) {
                    log("отчёт " + n + " не перенесён: " + t);
                }
            }
        } catch (Throwable t) {
            log("отчёты зонда не прочитались: " + t);
        }
        if (moved > 0) log("зонд: отчётов перенесено " + moved);
        if (pn.isEmpty() && moved == 0) log("Старых файлов зонда нет.");
    }

    /** Файлы из Загрузок — одним zip туда же. false — архив не записан (тогда ничего не удаляем). */
    private boolean zipUris(String rel, String zipName, List<String> names, List<Uri> uris, boolean deflate) {
        Uri zu = null;
        try {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, zipName);
            v.put(MediaStore.MediaColumns.MIME_TYPE, "application/zip");
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, rel);
            zu = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (zu == null) throw new java.io.IOException("Загрузки не приняли архив");
            try (OutputStream os = getContentResolver().openOutputStream(zu)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(os, 1 << 16));
                z.setLevel(deflate ? Deflater.BEST_SPEED : Deflater.NO_COMPRESSION);
                byte[] buf = new byte[1 << 16];
                for (int i = 0; i < names.size(); i++) {
                    z.putNextEntry(new ZipEntry(names.get(i)));
                    try (InputStream in = getContentResolver().openInputStream(uris.get(i))) {
                        if (in == null) throw new java.io.IOException("не открылся " + names.get(i));
                        int r;
                        while ((r = in.read(buf)) > 0) z.write(buf, 0, r);
                    }
                    z.closeEntry();
                }
                z.finish();
                z.flush();
            }
            return true;
        } catch (Throwable t) {
            log("  архив не записан: " + t + " — файлы оставлены как есть");
            if (zu != null) {
                try {
                    getContentResolver().delete(zu, null, null);
                } catch (Throwable ignored) {
                }
            }
            return false;
        }
    }

    // ================================================================ файлы

    /** Архив снимков скана: с 0.19 — «<скан>_photos.zip», раньше — «photos.zip». */
    private static Uri photosZip(Map<String, Uri> files) {
        if (files.containsKey("photos.zip")) return files.get("photos.zip");
        for (Map.Entry<String, Uri> e : files.entrySet()) if (e.getKey().endsWith("_photos.zip")) return e.getValue();
        return null;
    }

    /** frames.csv скана: рядом (до 0.19) или внутри архива снимков. */
    private String framesText(Map<String, Uri> files) throws Exception {
        if (files.containsKey("frames.csv")) return readText(files.get("frames.csv"));
        Uri z = photosZip(files);
        if (z == null) return "";
        try (InputStream in = getContentResolver().openInputStream(z)) {
            byte[] d = Zips.entry(in, "frames.csv");
            return d == null ? "" : new String(d, StandardCharsets.UTF_8);
        }
    }

    private Map<String, Uri> listFiles(String rel) {
        Map<String, Uri> m = new LinkedHashMap<>();
        String[] proj = {MediaStore.MediaColumns._ID, MediaStore.MediaColumns.DISPLAY_NAME};
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " = ?", new String[]{rel}, null)) {
            while (c != null && c.moveToNext()) {
                String name = c.getString(1);
                Uri u = ContentUris.withAppendedId(MediaStore.Downloads.EXTERNAL_CONTENT_URI, c.getLong(0));
                m.put(name, u);
                // на случай, если система дописала к имени своё расширение (frames.csv.bin и т. п.)
                for (String base : new String[]{"frames.csv", "cameras.txt"}) {
                    if (name.startsWith(base) && !m.containsKey(base)) m.put(base, u);
                }
            }
        }
        return m;
    }

    private String readText(Uri u) throws Exception {
        if (u == null) return "";
        try (InputStream is = getContentResolver().openInputStream(u)) {
            return new String(readAll(is), StandardCharsets.UTF_8);
        }
    }

    private static String readFile(File f) throws Exception {
        try (InputStream is = new FileInputStream(f)) {
            return new String(readAll(is), StandardCharsets.UTF_8);
        }
    }

    private static byte[] readAll(InputStream is) throws Exception {
        java.io.ByteArrayOutputStream bos = new java.io.ByteArrayOutputStream();
        byte[] buf = new byte[65536];
        int n;
        while ((n = is.read(buf)) > 0) bos.write(buf, 0, n);
        return bos.toByteArray();
    }

    private void save(String rel, String name, File f) {
        if (!f.exists()) return;
        try {
            saveBytes(rel, name, readAll(new FileInputStream(f)));
        } catch (Throwable t) {
            log("не сохранён " + name + ": " + t);
        }
    }

    private boolean saveBytes(String rel, String name, byte[] data) {
        try {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
            v.put(MediaStore.MediaColumns.MIME_TYPE, name.endsWith(".txt") ? "text/plain" : "application/octet-stream");
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, rel);
            Uri u = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (u == null) throw new java.io.IOException("Загрузки не приняли файл");
            try (OutputStream os = getContentResolver().openOutputStream(u)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                os.write(data);
            }
            return true;
        } catch (Throwable t) {
            log("не сохранён " + name + ": " + t);
            return false;
        }
    }

    private static void deleteTree(File f) {
        if (!f.exists()) return;
        File[] kids = f.listFiles();
        if (kids != null) for (File k : kids) deleteTree(k);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }

    // ================================================================ журнал на экране

    private void log(String s) {
        synchronized (log) {
            log.append(s).append('\n');
        }
        synchronized (uiPending) {
            uiPending.append(s).append('\n');
            if (uiPosted) return;
            uiPosted = true;
        }
        ui.postDelayed(this::flush, 300);
    }

    private void flush() {
        String chunk;
        synchronized (uiPending) {
            chunk = uiPending.toString();
            uiPending.setLength(0);
            uiPosted = false;
        }
        out.append(chunk);
        CharSequence t = out.getText();
        if (t.length() > 40000) out.setText(t.subSequence(t.length() - 20000, t.length()));
        scroll.post(() -> scroll.fullScroll(View.FOCUS_DOWN));
    }
}
