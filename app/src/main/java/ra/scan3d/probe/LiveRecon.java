package ra.scan3d.probe;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * Живое облако: пока идёт съёмка, после каждого снимка телефон сам пересчитывает положения камеры
 * и облако точек по уменьшенным копиям (1/4 ширины) и показывает результат.
 * Особые точки старых снимков не пересчитываются — считаются только у нового.
 * Окончательная модель по полным снимкам — по-прежнему кнопкой «Расчёт».
 *
 * Режим якорей (при своей живой модели): облако не строится, вместо него — положения снимков по их общему
 * расчёту и уточнённое фокусное расстояние. Живая модель по ним поправляет накопленный дрейф слежения.
 */
final class LiveRecon {

    interface Listener {
        void onCloud(CloudView.Cloud cloud, int images, long ms);

        void onStatus(String s);

        /** Режим якорей: положения сошедшихся снимков (номер из имени img_NNNN.jpg; поворот мир → камера, 9 чисел;
         *  центр камеры, 3 числа) и отношение уточнённого фокусного к заданному. */
        void onPoses(int[] ids, double[] r9, double[] c3, double focalRatio, int images, long ms);
    }

    private final Context ctx;
    private final Listener listener;
    private final ExecutorService decodeEx = Executors.newSingleThreadExecutor();
    private final ExecutorService runEx = Executors.newSingleThreadExecutor();
    private volatile boolean dirty, cancelled;
    private volatile Process current;
    private volatile File work;
    private volatile String k;
    private volatile boolean anchors;
    private volatile double fx0;
    private int images;

    LiveRecon(Context ctx, Listener listener) {
        this.ctx = ctx;
        this.listener = listener;
    }

    /** Новая съёмка: своя рабочая папка, калибровка полного снимка (уменьшается в 4 раза).
     *  anchorMode — считать только положения снимков для живой модели, без облака. */
    void start(String scan, double fx, double cx, double cy, boolean anchorMode) {
        cancelled = false;
        anchors = anchorMode;
        fx0 = fx / 4;
        // своя папка: папку files/live чистит и занимает живая модель
        final File w = new File(ctx.getFilesDir(), "sfm_live/" + scan);
        decodeEx.execute(() -> {
            deleteTree(new File(ctx.getFilesDir(), "sfm_live"));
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
                listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": снимок не принят — " + t.getMessage());
            }
        });
    }

    void cancel() {
        cancelled = true;
        Process p = current;
        if (p != null) p.destroy();
    }

    /** Последний расчёт положений снимков (режим якорей) — или null. */
    File camerasJson() {
        File w = work;
        return w == null ? null : new File(w, "reconstruction/cameras.json");
    }

    /** Дождаться, пока сохранятся все снимки и закончится последний расчёт (не дольше ms). true — успели. */
    boolean awaitIdle(long ms) {
        long end = SystemClock.elapsedRealtime() + ms;
        try {
            decodeEx.submit(() -> { }).get(ms, TimeUnit.MILLISECONDS);
            long left = Math.max(1, end - SystemClock.elapsedRealtime());
            runEx.submit(() -> { }).get(left, TimeUnit.MILLISECONDS);
            return true;
        } catch (Throwable t) {
            return false;
        }
    }

    private void runIfDirty() {
        if (!dirty || cancelled) return;
        dirty = false;
        File w = work;
        int n = images;
        if (w == null) return;
        if (n < 3) {
            listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": нужно ещё " + (3 - n) + " снимка");
            return;
        }
        long t0 = SystemClock.elapsedRealtime();
        File m = new File(w, "matches"), r = new File(w, "reconstruction");
        String sfm = m + "/sfm_data.json";
        try {
            listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": считаю по " + n + " снимкам…");
            if (!run(w, "SfMInit_ImageListing", "-i", w + "/images", "-o", m.getPath(), "-k", k, "-c", "3", "-g", "1")) return;
            if (!run(w, "ComputeFeatures", "-i", sfm, "-o", m.getPath(), "-m", "SIFT", "-p", "NORMAL")) return;
            // Для якорей важны пары «конец круга — начало»: они и держат расчёт без накопленной ошибки.
            // Поэтому все пары, пока снимков не больше круга (36 по 10°); дальше — соседние.
            boolean all = anchors ? n <= 36 : n <= 12;
            if (!run(w, "PairGenerator", "-i", sfm, "-o", m + "/pairs.bin", "-m", all ? "EXHAUSTIVE" : "CONTIGUOUS", "-c", anchors ? "12" : "8")) return;
            if (!run(w, "ComputeMatches", "-i", sfm, "-p", m + "/pairs.bin", "-o", m + "/matches.putative.bin", "-f", "1")) return;
            if (!run(w, "GeometricFilter", "-i", sfm, "-m", m + "/matches.putative.bin", "-g", "f", "-f", "1", "-o", m + "/matches.f.bin")) return;
            deleteTree(r);
            if (!run(w, "SfM", "-s", "INCREMENTAL", "-i", sfm, "-m", m.getPath(), "-M", "matches.f.bin", "-o", r.getPath())) {
                listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": снимки пока не сошлись — снимайте дальше");
                return;
            }
            if (anchors) {
                if (!run(w, "ConvertSfM_DataFormat", "-i", r + "/sfm_data.bin", "-o", r + "/cameras.json", "-V", "-I", "-E")) return;
                readPoses(new File(r, "cameras.json"), n, SystemClock.elapsedRealtime() - t0);
                return;
            }
            if (!run(w, "ComputeSfM_DataColor", "-i", r + "/sfm_data.bin", "-o", r + "/cloud.ply")) return;
            CloudView.Cloud c = CloudView.loadPly(r + "/cloud.ply");
            if (!cancelled) listener.onCloud(c, n, SystemClock.elapsedRealtime() - t0);
        } catch (Throwable t) {
            listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": " + t.getMessage());
        }
    }

    /** Положения снимков из cameras.json (OpenMVG: поворот — мир → камера по строкам, центр камеры). */
    private void readPoses(File f, int n, long ms) throws Exception {
        JSONObject j = new JSONObject(new String(java.nio.file.Files.readAllBytes(f.toPath()), "UTF-8"));
        Map<Integer, JSONObject> ext = new HashMap<>();
        JSONArray ea = j.getJSONArray("extrinsics");
        for (int i = 0; i < ea.length(); i++) {
            JSONObject e = ea.getJSONObject(i);
            ext.put(e.getInt("key"), e.getJSONObject("value"));
        }
        double focal = 0;
        JSONArray ia = j.optJSONArray("intrinsics");
        if (ia != null && ia.length() == 1) {
            JSONObject d = ia.getJSONObject(0).getJSONObject("value").getJSONObject("ptr_wrapper").getJSONObject("data");
            focal = d.optDouble("focal_length", 0);
        }
        List<Integer> ids = new ArrayList<>();
        List<double[]> rs = new ArrayList<>(), cs = new ArrayList<>();
        JSONArray va = j.getJSONArray("views");
        for (int i = 0; i < va.length(); i++) {
            JSONObject d = va.getJSONObject(i).getJSONObject("value").getJSONObject("ptr_wrapper").getJSONObject("data");
            String name = d.getString("filename");
            JSONObject e = ext.get(d.getInt("id_pose"));
            if (e == null || !name.startsWith("img_")) continue;
            int id;
            try {
                id = Integer.parseInt(name.substring(4, name.indexOf('.')));
            } catch (Throwable t) {
                continue;
            }
            JSONArray rot = e.getJSONArray("rotation"), c = e.getJSONArray("center");
            double[] r = new double[9];
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++) r[a * 3 + b] = rot.getJSONArray(a).getDouble(b);
            ids.add(id);
            rs.add(r);
            cs.add(new double[]{c.getDouble(0), c.getDouble(1), c.getDouble(2)});
        }
        int[] idA = new int[ids.size()];
        double[] r9 = new double[ids.size() * 9], c3 = new double[ids.size() * 3];
        for (int i = 0; i < idA.length; i++) {
            idA[i] = ids.get(i);
            System.arraycopy(rs.get(i), 0, r9, i * 9, 9);
            System.arraycopy(cs.get(i), 0, c3, i * 3, 3);
        }
        double ratio = focal > 0 && fx0 > 0 ? focal / fx0 : 0;
        if (!cancelled) listener.onPoses(idA, r9, c3, ratio, n, ms);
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
            listener.onStatus((anchors ? "снимки-якоря" : "живое облако") + ": " + tool + " — код " + code + (tail.isEmpty() ? "" : ": " + tail.peekLast()));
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
