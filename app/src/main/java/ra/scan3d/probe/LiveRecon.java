package ra.scan3d.probe;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.os.SystemClock;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Живое облако: пока идёт съёмка, после каждого снимка телефон сам пересчитывает положения камеры
 * и облако точек по уменьшенным копиям (1/4 ширины) и показывает результат.
 * Особые точки старых снимков не пересчитываются — считаются только у нового.
 * Окончательная модель по полным снимкам — по-прежнему кнопкой «Расчёт».
 */
final class LiveRecon {

    interface Listener {
        void onCloud(CloudView.Cloud cloud, int images, long ms);

        void onStatus(String s);
    }

    private final Context ctx;
    private final Listener listener;
    private final ExecutorService decodeEx = Executors.newSingleThreadExecutor();
    private final ExecutorService runEx = Executors.newSingleThreadExecutor();
    private volatile boolean dirty, cancelled;
    private volatile Process current;
    private volatile File work;
    private volatile String k;
    private int images;

    LiveRecon(Context ctx, Listener listener) {
        this.ctx = ctx;
        this.listener = listener;
    }

    /** Новая съёмка: своя рабочая папка, калибровка полного снимка (уменьшается в 4 раза). */
    void start(String scan, double fx, double cx, double cy) {
        cancelled = false;
        final File w = new File(ctx.getFilesDir(), "live/" + scan);
        decodeEx.execute(() -> {
            deleteTree(new File(ctx.getFilesDir(), "live"));
            //noinspection ResultOfMethodCallIgnored
            new File(w, "images").mkdirs();
            images = 0;
        });
        work = w;
        k = String.format(Locale.US, "%.3f;0;%.3f;0;%.3f;%.3f;0;0;1", fx / 4, cx / 4, fx / 4, cy / 4);
    }

    /** Новый резкий снимок: уменьшить в 4 раза и пересчитать облако. */
    void addImage(String name, byte[] jpeg) {
        final File w = work;
        if (w == null || cancelled) return;
        decodeEx.execute(() -> {
            try {
                BitmapFactory.Options o = new BitmapFactory.Options();
                o.inSampleSize = 4; // 4624x3472 → 1156x868: декодер сразу читает в 4 раза меньше
                Bitmap bm = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, o);
                if (bm == null) return;
                try (OutputStream os = new FileOutputStream(new File(w, "images/" + name))) {
                    bm.compress(Bitmap.CompressFormat.JPEG, 92, os);
                }
                bm.recycle();
                images++;
                dirty = true;
                runEx.execute(this::runIfDirty);
            } catch (Throwable t) {
                listener.onStatus("живое облако: снимок не принят — " + t.getMessage());
            }
        });
    }

    void cancel() {
        cancelled = true;
        Process p = current;
        if (p != null) p.destroy();
    }

    private void runIfDirty() {
        if (!dirty || cancelled) return;
        dirty = false;
        File w = work;
        int n = images;
        if (w == null) return;
        if (n < 3) {
            listener.onStatus("живое облако: нужно ещё " + (3 - n) + " снимка");
            return;
        }
        long t0 = SystemClock.elapsedRealtime();
        File m = new File(w, "matches"), r = new File(w, "reconstruction");
        String sfm = m + "/sfm_data.json";
        try {
            listener.onStatus("живое облако: считаю по " + n + " снимкам…");
            if (!run(w, "SfMInit_ImageListing", "-i", w + "/images", "-o", m.getPath(), "-k", k, "-c", "3", "-g", "1")) return;
            if (!run(w, "ComputeFeatures", "-i", sfm, "-o", m.getPath(), "-m", "SIFT", "-p", "NORMAL")) return;
            if (!run(w, "PairGenerator", "-i", sfm, "-o", m + "/pairs.bin", "-m", n <= 12 ? "EXHAUSTIVE" : "CONTIGUOUS", "-c", "8")) return;
            if (!run(w, "ComputeMatches", "-i", sfm, "-p", m + "/pairs.bin", "-o", m + "/matches.putative.bin", "-f", "1")) return;
            if (!run(w, "GeometricFilter", "-i", sfm, "-m", m + "/matches.putative.bin", "-g", "f", "-f", "1", "-o", m + "/matches.f.bin")) return;
            deleteTree(r);
            if (!run(w, "SfM", "-s", "INCREMENTAL", "-i", sfm, "-m", m.getPath(), "-M", "matches.f.bin", "-o", r.getPath())) {
                listener.onStatus("живое облако: снимки пока не сошлись — снимайте дальше");
                return;
            }
            if (!run(w, "ComputeSfM_DataColor", "-i", r + "/sfm_data.bin", "-o", r + "/cloud.ply")) return;
            CloudView.Cloud c = CloudView.loadPly(r + "/cloud.ply");
            if (!cancelled) listener.onCloud(c, n, SystemClock.elapsedRealtime() - t0);
        } catch (Throwable t) {
            listener.onStatus("живое облако: " + t.getMessage());
        }
    }

    /** Запуск программы OpenMVG; последние строки вывода — в состояние при ошибке. */
    private boolean run(File dir, String tool, String... args) throws Exception {
        if (cancelled) return false;
        List<String> cmd = new ArrayList<>();
        cmd.add(ctx.getApplicationInfo().nativeLibraryDir + "/libomvg_" + tool + ".so");
        for (String a : args) cmd.add(a);
        ProcessBuilder pb = new ProcessBuilder(cmd).directory(dir).redirectErrorStream(true);
        pb.environment().put("TMPDIR", ctx.getCacheDir().getPath());
        pb.environment().put("LD_LIBRARY_PATH", ctx.getApplicationInfo().nativeLibraryDir);
        Process p = pb.start();
        current = p;
        ArrayDeque<String> tail = new ArrayDeque<>();
        try (InputStream is = new java.io.BufferedInputStream(p.getInputStream())) {
            StringBuilder line = new StringBuilder();
            int ch;
            while ((ch = is.read()) != -1) {
                if (ch == '\n' || ch == '\r') {
                    if (line.length() > 0) {
                        tail.add(line.toString());
                        if (tail.size() > 5) tail.poll();
                        line.setLength(0);
                    }
                } else if (line.length() < 300) {
                    line.append((char) ch);
                }
            }
        }
        int code = p.waitFor();
        current = null;
        if (code != 0 && !cancelled && !tool.equals("SfM")) {
            listener.onStatus("живое облако: " + tool + " — код " + code + (tail.isEmpty() ? "" : ": " + tail.peekLast()));
        }
        return code == 0;
    }

    private static void deleteTree(File f) {
        if (!f.exists()) return;
        File[] kids = f.listFiles();
        if (kids != null) for (File c : kids) deleteTree(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }
}
