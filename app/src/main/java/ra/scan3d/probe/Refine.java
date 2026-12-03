package ra.scan3d.probe;

import android.content.Context;
import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.InputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Уточнение модели после живой съёмки (0.21). Положения ключевых кадров считаются по самим кадрам программами
 * OpenMVG (те же, что в «Расчёте» по снимкам), затем движок заново считает глубину каждого кадра с этими
 * положениями и сшивает модель без подгонки карт к модели. Основание — разбор миски 03.12 (Г-8 в
 * docs/hypotheses.md): с положениями слежения карты глубины кривые, с положениями по кадрам модель ровная
 * и не плывёт по масштабу. Масштаб и система — как у слежения на старте съёмки.
 * <p>
 * Работает в папке живой съёмки: kf/ (кадры и keyframes.csv), live_log.txt. Пишет refined_model.ply,
 * refine_poses.csv и sfm/ (poses.csv — положения по кадрам, refine_log.txt — ход расчёта); большие
 * промежуточные файлы удаляет. Минута-две на телефоне; вызывать не из потока экрана.
 */
final class Refine {
    interface Note {
        void say(String s);
    }

    private final Context ctx;
    private final File dir, kf, work, img, mvg;
    private final Note note;
    private final StringBuilder log = new StringBuilder();
    private final int threads = Math.max(2, Runtime.getRuntime().availableProcessors());

    Refine(Context ctx, File liveDir, Note note) {
        this.ctx = ctx;
        this.dir = liveDir;
        this.note = note;
        kf = new File(liveDir, "kf");
        work = new File(liveDir, "sfm");
        img = new File(work, "img");
        mvg = new File(work, "m");
    }

    /** Шаг уточнения: на экран и в журнал на диске (журнал пишется сразу — видно, где прервалось). */
    private void step(String s) {
        note.say(s);
        log.append("== ").append(s).append('\n');
        persist();
    }

    private void persist() {
        try (Writer w = new OutputStreamWriter(new FileOutputStream(new File(work, "refine_log.txt")), StandardCharsets.UTF_8)) {
            w.write(log.toString());
        } catch (Throwable ignored) {
        }
    }

    /** Уточнить; up — «верх» в системе слежения (или null). Возвращает отчёт; модель — refined_model.ply, если вышла. */
    String run(double[] up) {
        long t0 = SystemClock.elapsedRealtime();
        String r;
        try {
            r = steps(up);
        } catch (Throwable t) {
            r = "уточнение: ошибка " + t;
        }
        r += String.format(Locale.US, " (всего %.0f с)", (SystemClock.elapsedRealtime() - t0) / 1000.0);
        log.append(r).append('\n');
        persist();
        // большое (признаки, пары, копии кадров, промежуточные облака) — не нужно
        deleteRec(img);
        deleteRec(mvg);
        for (String sub : new String[]{"r", "r2"}) {
            File[] l = new File(work, sub).listFiles();
            if (l != null) for (File f : l) if (!f.getName().equals("poses.json")) deleteRec(f);
        }
        return r;
    }

    private String steps(double[] up) throws Exception {
        if (!new File(bin("SfM")).exists()) return "уточнение: в этой сборке нет программ расчёта";
        File[] ppm = kf.listFiles((d, n) -> n.startsWith("kf_") && n.endsWith(".ppm"));
        if (ppm == null || ppm.length < 20) return "уточнение: мало ключевых кадров (" + (ppm == null ? 0 : ppm.length) + ")";
        Arrays.sort(ppm);
        deleteRec(work);
        if (!img.mkdirs() || !mvg.mkdirs()) return "уточнение: не создать рабочую папку";
        // только цветные кадры (в kf/ рядом лежат карты глубины — расчёту они не нужны)
        for (File f : ppm) {
            File to = new File(img, f.getName());
            try {
                Files.createLink(to.toPath(), f.toPath());
            } catch (Throwable e) {
                Files.copy(f.toPath(), to.toPath());
            }
        }
        double[] k = intrinsics();
        if (k == null) return "уточнение: нет калибровки в keyframes.csv";
        final int n = ppm.length;
        String sfmData = new File(mvg, "sfm_data.json").getPath();
        step("положения по кадрам: признаки (1 из 4)");
        if (!run("SfMInit_ImageListing", "-i", img.getPath(), "-o", mvg.getPath(), "-k",
                String.format(Locale.US, "%.4f;0;%.4f;0;%.4f;%.4f;0;0;1", k[0], k[2], k[1], k[3]), "-c", "1", "-g", "1"))
            return "уточнение: не составился список кадров";
        // SIFT с увеличением кадра (ULTRA): на кадрах 320×240 иначе ~40 точек на кадр и расчёт не сходится
        if (!run("ComputeFeatures", "-i", sfmData, "-o", mvg.getPath(), "-m", "SIFT", "-p", "ULTRA", "-n", String.valueOf(threads)))
            return "уточнение: не посчитались признаки";
        // пары: каждый кадр с 8 следующими (соседи по времени) + редкая сетка «все со всеми» — для замыкания круга
        File pairs = new File(work, "pairs.txt");
        int np = writePairs(pairs, n, 8, Math.max(4, n / 60));
        step("положения по кадрам: сопоставление (2 из 4)");
        if (!run("ComputeMatches", "-i", sfmData, "-p", pairs.getPath(), "-o", new File(mvg, "matches.putative.bin").getPath(), "-n", "AUTO"))
            return "уточнение: не сопоставились кадры";
        if (!run("GeometricFilter", "-i", sfmData, "-m", new File(mvg, "matches.putative.bin").getPath(), "-g", "e", "-o",
                new File(mvg, "matches.e.bin").getPath()))
            return "уточнение: не прошла проверка сопоставлений";
        step("положения по кадрам: расчёт (3 из 4)");
        // общий расчёт быстрее; если он поставил не все кадры — пошаговый (медленнее, но надёжнее)
        Map<Integer, double[]> poses = solve("GLOBAL", "r");
        if (poses.size() < 0.95 * n) {
            log.append(String.format(Locale.US, "общий расчёт поставил %d из %d кадров — пошаговый\n", poses.size(), n));
            Map<Integer, double[]> p2 = solve("INCREMENTAL", "r2");
            if (p2.size() > poses.size()) poses = p2;
        }
        if (poses.size() < 20) return String.format(Locale.US, "уточнение: по кадрам сошлось %d из %d — мало", poses.size(), n);
        File pc = new File(work, "poses.csv");
        try (Writer w = new OutputStreamWriter(new FileOutputStream(pc), StandardCharsets.US_ASCII)) {
            for (Map.Entry<Integer, double[]> e : poses.entrySet()) {
                StringBuilder s = new StringBuilder().append(e.getKey());
                for (double v : e.getValue()) s.append(',').append(String.format(Locale.US, "%.9f", v));
                w.write(s.append('\n').toString());
            }
        }
        String head = String.format(Locale.US, "положения по кадрам: %d из %d (пар %d)", poses.size(), n, np);
        log.append(head).append('\n');
        step("глубина заново (4 из 4)");
        long t = SystemClock.elapsedRealtime();
        String r = LiveFusion.refine(kf.getPath(), new File(dir, "live_log.txt").getPath(), pc.getPath(),
                new File(dir, "refined_model.ply").getPath(), threads, up,
                (d, tot) -> note.say(String.format(Locale.US, "глубина заново (4 из 4): %d из %d кадров", d, tot)));
        log.append(String.format(Locale.US, "  [уточнение: %.0f с]\n", (SystemClock.elapsedRealtime() - t) / 1000.0));
        return head + "; " + r;
    }

    /** Расчёт положений (GLOBAL или INCREMENTAL) в подпапку out; положения по номеру кадра: R (9, мир→камера), центр (3). */
    private Map<Integer, double[]> solve(String how, String out) throws Exception {
        Map<Integer, double[]> res = new TreeMap<>();
        File o = new File(work, out);
        if (!o.mkdirs() && !o.isDirectory()) return res;
        if (!run("SfM", "-s", how, "-i", new File(mvg, "sfm_data.json").getPath(), "-m", mvg.getPath(), "-M", "matches.e.bin",
                "-o", o.getPath(), "-f", "NONE")) return res;
        File js = new File(o, "poses.json");
        if (!run("ConvertSfM_DataFormat", "-i", new File(o, "sfm_data.bin").getPath(), "-o", js.getPath(), "-V", "-E")) return res;
        JSONObject d = new JSONObject(new String(Files.readAllBytes(js.toPath()), StandardCharsets.UTF_8));
        Map<Integer, String> names = new TreeMap<>();   // id_pose → имя файла
        JSONArray views = d.getJSONArray("views");
        for (int i = 0; i < views.length(); i++) {
            JSONObject v = views.getJSONObject(i).getJSONObject("value").getJSONObject("ptr_wrapper").getJSONObject("data");
            names.put(v.getInt("id_pose"), v.getString("filename"));
        }
        JSONArray ext = d.optJSONArray("extrinsics");
        if (ext == null) return res;
        for (int i = 0; i < ext.length(); i++) {
            JSONObject e = ext.getJSONObject(i);
            String fn = names.get(e.getInt("key"));
            if (fn == null || !fn.startsWith("kf_")) continue;
            int id = Integer.parseInt(fn.substring(3, fn.indexOf('.')));
            JSONObject v = e.getJSONObject("value");
            JSONArray R = v.getJSONArray("rotation"), C = v.getJSONArray("center");
            double[] p = new double[12];
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) p[r * 3 + c] = R.getJSONArray(r).getDouble(c);
            for (int c = 0; c < 3; c++) p[9 + c] = C.getDouble(c);
            res.put(id, p);
        }
        log.append(String.format(Locale.US, "%s: поставлено кадров %d\n", how, res.size()));
        return res;
    }

    private static int writePairs(File f, int n, int win, int step) throws Exception {
        List<int[]> l = new ArrayList<>();
        java.util.Set<Long> seen = new java.util.HashSet<>();
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j <= Math.min(n - 1, i + win); j++) if (seen.add((long) i * n + j)) l.add(new int[]{i, j});
        for (int a = 0; a < n; a += step)
            for (int b = a + step; b < n; b += step) if (seen.add((long) a * n + b)) l.add(new int[]{a, b});
        Map<Integer, StringBuilder> rows = new TreeMap<>();
        for (int[] p : l) {
            StringBuilder s = rows.get(p[0]);
            if (s == null) rows.put(p[0], s = new StringBuilder().append(p[0]));
            s.append(' ').append(p[1]);
        }
        try (Writer w = new OutputStreamWriter(new FileOutputStream(f), StandardCharsets.US_ASCII)) {
            for (StringBuilder s : rows.values()) w.write(s.append('\n').toString());
        }
        return l.size();
    }

    /** fx, fy, cx, cy кадров из kf/keyframes.csv. */
    private double[] intrinsics() {
        try (BufferedReader r = new BufferedReader(new FileReader(new File(kf, "keyframes.csv")))) {
            List<String> h = Arrays.asList(r.readLine().split(","));
            String[] v = r.readLine().split(",");
            return new double[]{Double.parseDouble(v[h.indexOf("fx")]), Double.parseDouble(v[h.indexOf("fy")]),
                    Double.parseDouble(v[h.indexOf("cx")]), Double.parseDouble(v[h.indexOf("cy")])};
        } catch (Throwable t) {
            return null;
        }
    }

    private String bin(String tool) {
        return ctx.getApplicationInfo().nativeLibraryDir + "/libomvg_" + tool + ".so";
    }

    /** Запустить программу расчёта; в журнал — последние строки её вывода (без полос прогресса). */
    private boolean run(String tool, String... args) throws Exception {
        List<String> cmd = new ArrayList<>();
        cmd.add(bin(tool));
        cmd.addAll(Arrays.asList(args));
        ProcessBuilder pb = new ProcessBuilder(cmd).directory(work).redirectErrorStream(true);
        pb.environment().put("TMPDIR", ctx.getCacheDir().getPath());
        pb.environment().put("LD_LIBRARY_PATH", ctx.getApplicationInfo().nativeLibraryDir);
        long t = SystemClock.elapsedRealtime();
        Process p = pb.start();
        ArrayList<String> tail = new ArrayList<>();
        StringBuilder line = new StringBuilder();
        try (InputStream is = new java.io.BufferedInputStream(p.getInputStream())) {
            int ch;
            while ((ch = is.read()) != -1) {
                if (ch == '\n' || ch == '\r') {
                    if (line.length() > 0) {
                        String s = line.toString();
                        if (!s.matches("[\\s*|0-9%-]*")) {
                            tail.add(s);
                            if (tail.size() > 12) tail.remove(0);
                        }
                        line.setLength(0);
                    }
                } else if (line.length() < 300) line.append((char) ch);
            }
        }
        int code = p.waitFor();
        log.append(String.format(Locale.US, "[%s: код %d, %.1f с]\n", tool, code, (SystemClock.elapsedRealtime() - t) / 1000.0));
        for (String s : tail) log.append("  ").append(s).append('\n');
        persist();
        return code == 0;
    }

    private static void deleteRec(File f) {
        File[] l = f.listFiles();
        if (l != null) for (File c : l) deleteRec(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }
}
