package ra.scan3d.probe;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.net.Uri;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.widget.Toast;

import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;

/**
 * «Уточнить заново» (с 0.27): скан, снятый раньше, уточняется по кадрам и журналу из его архива разбора — тем же
 * кодом, что после «Стоп» в этой версии. Нужно, когда уточнение тогда не вышло или стало лучше (коробка №11:
 * в 0.25 положения сошлись у 13 кадров из 106, в 0.26 по тем же кадрам — у 254 из 316).
 * <p>
 * Если вышло, модель в папке скана заменяется уточнённой, прежняя кладётся в архив разбора (model_before.ply),
 * туда же — журнал прежнего уточнения (sfm_before/) и нового (sfm/). Пока идёт, новая съёмка не начинается;
 * прервать — дважды «Старт», как обычное уточнение.
 */
final class Rerefine {
    private static final ExecutorService EXEC = Executors.newSingleThreadExecutor();

    private Rerefine() {
    }

    /** false — уже идёт работа после съёмки или другое уточнение. */
    static boolean start(Context ctx, String name, Uri razbor, Uri model) {
        synchronized (Rerefine.class) {
            if (CaptureActivity.afterScan) return false;
            CaptureActivity.afterScan = true;
            CaptureActivity.busyName = name;
            CaptureActivity.refiningName = name;
            CaptureActivity.workSince = SystemClock.elapsedRealtime();
            CaptureActivity.workNote = "уточняю заново: распаковываю архив…";
        }
        final Context app = ctx.getApplicationContext();
        EXEC.execute(() -> {
            WorkService.start(app);
            File dir = new File(app.getFilesDir(), "rerefine/" + name);
            String msg;
            try {
                msg = run(app, name, razbor, model, dir);
            } catch (Throwable t) {
                msg = "Скан " + ScansActivity.title(name) + ": уточнить заново не вышло — " + t;
            } finally {
                CaptureActivity.activeRefine = null;
                deleteRec(dir);
                CaptureActivity.refiningName = "";
                CaptureActivity.workNote = "";
                CaptureActivity.busyName = "";
                CaptureActivity.workSince = 0;
                CaptureActivity.afterScan = false;
                WorkService.stop(app);
            }
            final String m = msg;
            new Handler(Looper.getMainLooper()).post(() -> Toast.makeText(app, m, Toast.LENGTH_LONG).show());
        });
        return true;
    }

    private static String run(Context app, String name, Uri razbor, Uri model, File dir) throws Exception {
        final String who = "Скан " + ScansActivity.title(name);
        deleteRec(dir.getParentFile());   // и остатки прерванных повторных уточнений (идёт всегда одно)
        if (!dir.mkdirs()) return who + ": не создать рабочую папку";
        unzip(app, razbor, dir);
        File kf = new File(dir, "kf");
        if (!new File(kf, "keyframes.csv").exists() || !new File(dir, "live_log.txt").exists())
            return who + ": в архиве разбора нет кадров или журнала — уточнять не по чему";
        CaptureActivity.workNote = "уточняю заново: готовлю кадры…";
        List<File> made = toPpm(kf);
        // прежнее уточнение — рядом (уточнение начинает с чистой папки sfm/)
        File sfm = new File(dir, "sfm");
        if (sfm.isDirectory()) {
            File to = new File(dir, "sfm_before");
            for (int i = 2; to.exists(); i++) to = new File(dir, "sfm_before_" + i);
            if (!sfm.renameTo(to)) deleteRec(sfm);
        }
        CaptureActivity.workNote = "уточняю заново по кадрам (до 10 мин)…";
        Refine r = new Refine(app, dir, st -> CaptureActivity.workNote = "уточняю заново: " + st);
        CaptureActivity.activeRefine = r;
        String rep;
        try {
            rep = r.run(null);   // «верх мира» уточнение возьмёт из журнала
        } finally {
            CaptureActivity.activeRefine = null;
        }
        File rf = new File(dir, "refined_model.ply");
        boolean replaced = false;
        if (rf.exists() && model != null) {
            CaptureActivity.workNote = "уточняю заново: записываю модель…";
            File before = new File(dir, "model_before.ply");
            for (int i = 2; before.exists(); i++) before = new File(dir, "model_before_" + i + ".ply");
            if (copy(app, model, before)) replaced = writeTo(app, model, rf);
        }
        // архив разбора — заново: всё, что было, плюс прежняя модель и журналы уточнений; копии кадров PPM не нужны
        CaptureActivity.workNote = "уточняю заново: дописываю архив для разбора…";
        for (File f : made) deleteRec(f);
        List<Zips.Item> items = new ArrayList<>();
        collect(dir, "", items, rf);
        String e = Zips.rewrite(app, razbor, items);
        String tail = e != null ? " Архив для разбора не дописан: " + e : "";
        if (replaced) return who + ": модель уточнена заново. " + rep + tail;
        if (rf.exists()) return who + ": уточнилось, но модель не записалась (прежняя на месте). " + rep + tail;
        return who + ": уточнить заново не вышло, модель прежняя. " + rep + tail;
    }

    /** Все записи архива — в папку dir (без выхода за её пределы). */
    private static void unzip(Context app, Uri zip, File dir) throws Exception {
        final String root = dir.getCanonicalPath() + File.separator;
        try (InputStream raw = app.getContentResolver().openInputStream(zip)) {
            if (raw == null) throw new java.io.IOException("архив не открылся");
            try (ZipInputStream z = new ZipInputStream(new java.io.BufferedInputStream(raw, 1 << 16))) {
                ZipEntry en;
                byte[] buf = new byte[1 << 16];
                while ((en = z.getNextEntry()) != null) {
                    if (en.isDirectory()) continue;
                    File out = new File(dir, en.getName());
                    if (!out.getCanonicalPath().startsWith(root)) continue;
                    File p = out.getParentFile();
                    if (p != null && !p.isDirectory() && !p.mkdirs()) continue;
                    try (OutputStream os = new BufferedOutputStream(new FileOutputStream(out), 1 << 16)) {
                        int n;
                        while ((n = z.read(buf)) > 0) os.write(buf, 0, n);
                    }
                }
            }
        }
    }

    /** Кадры kf_NNNN.jpg → kf_NNNN.ppm (уточнение читает PPM). Возвращает сделанные копии (их потом удалить). */
    private static List<File> toPpm(File kf) throws Exception {
        List<File> made = new ArrayList<>();
        File[] jpgs = kf.listFiles((d, n) -> n.startsWith("kf_") && n.endsWith(".jpg"));
        if (jpgs == null) return made;
        for (File j : jpgs) {
            File ppm = new File(kf, j.getName().substring(0, j.getName().length() - 4) + ".ppm");
            if (ppm.exists()) continue;
            Bitmap b = BitmapFactory.decodeFile(j.getPath());
            if (b == null) continue;
            final int w = b.getWidth(), h = b.getHeight();
            int[] px = new int[w * h];
            b.getPixels(px, 0, w, 0, 0, w, h);
            b.recycle();
            byte[] rgb = new byte[w * h * 3];
            for (int i = 0; i < px.length; i++) {
                rgb[i * 3] = (byte) (px[i] >> 16);
                rgb[i * 3 + 1] = (byte) (px[i] >> 8);
                rgb[i * 3 + 2] = (byte) px[i];
            }
            try (OutputStream os = new BufferedOutputStream(new FileOutputStream(ppm), 1 << 16)) {
                os.write(("P6\n" + w + " " + h + "\n255\n").getBytes(java.nio.charset.StandardCharsets.US_ASCII));
                os.write(rgb);
            }
            made.add(ppm);
        }
        return made;
    }

    private static void collect(File f, String rel, List<Zips.Item> out, File skip) {
        if (f.isDirectory()) {
            File[] l = f.listFiles();
            if (l == null) return;
            java.util.Arrays.sort(l);
            for (File c : l) collect(c, rel.isEmpty() ? c.getName() : rel + "/" + c.getName(), out, skip);
        } else if (!f.equals(skip) && !rel.isEmpty()) {
            out.add(Zips.Item.file(rel, f));
        }
    }

    private static boolean copy(Context app, Uri from, File to) {
        try (InputStream in = app.getContentResolver().openInputStream(from); OutputStream os = new FileOutputStream(to)) {
            if (in == null) return false;
            byte[] buf = new byte[1 << 16];
            int n;
            while ((n = in.read(buf)) > 0) os.write(buf, 0, n);
            return true;
        } catch (Throwable t) {
            return false;
        }
    }

    private static boolean writeTo(Context app, Uri u, File src) {
        try (OutputStream os = app.getContentResolver().openOutputStream(u, "wt"); InputStream in = new FileInputStream(src)) {
            if (os == null) return false;
            byte[] buf = new byte[1 << 16];
            int n;
            while ((n = in.read(buf)) > 0) os.write(buf, 0, n);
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
}
