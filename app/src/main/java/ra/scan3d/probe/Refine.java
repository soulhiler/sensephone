package ra.scan3d.probe;

import android.content.Context;
import android.os.SystemClock;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.OutputStreamWriter;
import java.io.RandomAccessFile;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.TimeUnit;

/**
 * Уточнение модели после живой съёмки (с 0.21). Положения ключевых кадров считаются по самим кадрам программами
 * OpenMVG (те же, что в «Расчёте» по снимкам), затем движок заново считает глубину каждого кадра с этими
 * положениями и сшивает модель без подгонки карт к модели. Основание — разбор миски 03.12 (Г-8 в
 * docs/hypotheses.md): с положениями слежения карты глубины кривые, с положениями по кадрам модель ровная
 * и не плывёт по масштабу. Масштаб и система — как у слежения на старте съёмки.
 * <p>
 * С 0.24 — с ограничением времени и прерыванием: стул 03.12 (скан №9) простоял на расчёте положений больше
 * 10 минут. Прервано или не уложилось — остаётся живая модель.
 * <p>
 * С 0.26 — снова все кадры (до 400) и вторая попытка с другими признаками. Белая коробка на глянцевом столе
 * 04.12 (скан №11): из каждого третьего кадра (так было с 0.24) по SIFT сошлось 13 из 106, по всем кадрам — 106
 * из 316, а по признакам AKAZE на всех кадрах — 205 (общий расчёт) и 254 (пошаговый). На миске и стуле SIFT
 * сходится почти полностью (241–244 из 244, 195 из 196) — он остаётся первым. Медленность телефона, ради которой
 * кадры прореживались, исправлена в 0.25 (служба на переднем плане): на коробке все шаги по 106 кадрам — 47 с.
 * Время на положения — до 8 минут (две попытки), на глубину и сшивание — ещё до 3.
 * <p>
 * Работает в папке живой съёмки: kf/ (кадры и keyframes.csv), live_log.txt. Пишет refined_model.ply,
 * refine_poses.csv и sfm/ (poses.csv — положения по кадрам, refine_log.txt — ход расчёта, пишется после
 * каждого шага); большие промежуточные файлы удаляет. Вызывать не из потока экрана.
 */
final class Refine {
    interface Note {
        void say(String s);
    }

    static final int MAX_FRAMES = 400;                 // больше кадров расчёту положений не даём (прореживание рвёт связи)
    static final long SFM_BUDGET_MS = 8 * 60_000L;     // на положения по кадрам (обе попытки)
    static final double SECOND_TRY_BELOW = 0.8;        // по SIFT сошлось меньше этой доли кадров — вторая попытка, AKAZE
    static final long DEPTH_BUDGET_MS = 3 * 60_000L;   // на глубину заново и сшивание

    private final Context ctx;
    private final File dir, kf, work, img, mvg, mvg2;
    private final Note note;
    private final StringBuffer log = new StringBuffer();   // пишут два потока: расчёт и события экрана
    private final int threads = Math.max(2, Runtime.getRuntime().availableProcessors());
    private final long t0 = SystemClock.elapsedRealtime();
    private final long deadline = t0 + SFM_BUDGET_MS;
    private volatile boolean cancelled;
    private volatile Process current;

    Refine(Context ctx, File liveDir, Note note) {
        this.ctx = ctx;
        this.dir = liveDir;
        this.note = note;
        kf = new File(liveDir, "kf");
        work = new File(liveDir, "sfm");
        img = new File(work, "img");
        mvg = new File(work, "m");
        mvg2 = new File(work, "m2");
    }

    /** Прервать (из любого потока): идущая программа расчёта останавливается, остаётся живая модель. */
    void cancel() {
        cancelled = true;
        Process p = current;
        if (p != null) p.destroy();
        LiveFusion.cancelRefine();
    }

    /** Сколько идёт уточнение, «м:сс». */
    String elapsed() {
        long s = (SystemClock.elapsedRealtime() - t0) / 1000;
        return String.format(Locale.US, "%d:%02d", s / 60, s % 60);
    }

    /** Событие по ходу уточнения (например, приложение ушло с экрана) — в журнал со временем. */
    synchronized void event(String s) {
        log.append("-- ").append(elapsed()).append(' ').append(s).append('\n');
        persist();
    }

    /** Процессорное время завершившихся дочерних программ, с (из /proc/self/stat: cutime + cstime). */
    private static double childCpu() {
        try (BufferedReader r = new BufferedReader(new FileReader("/proc/self/stat"))) {
            String s = r.readLine();
            String[] f = s.substring(s.lastIndexOf(')') + 2).split(" ");
            return (Long.parseLong(f[13]) + Long.parseLong(f[14])) / 100.0;
        } catch (Throwable t) {
            return -1;
        }
    }

    /** Шаг уточнения: на экран и в журнал на диске (журнал пишется сразу — видно, где прервалось). */
    private synchronized void step(String s) {
        note.say(s);
        log.append("== ").append(elapsed()).append(' ').append(s).append('\n');
        persist();
    }

    private synchronized void persist() {
        try (Writer w = new OutputStreamWriter(new FileOutputStream(new File(work, "refine_log.txt")), StandardCharsets.UTF_8)) {
            w.write(log.toString());
        } catch (Throwable ignored) {
        }
    }

    /** Уточнить; up — «верх» в системе слежения (или null). Возвращает отчёт; модель — refined_model.ply, если вышла. */
    String run(double[] up) {
        String r;
        try {
            r = steps(up);
        } catch (Throwable t) {
            r = "уточнение: ошибка " + t;
        }
        if (cancelled && !r.contains("прерван")) r += " — прервано";
        r += " (всего " + elapsed() + ")";
        log.append(r).append('\n');
        persist();
        // большое (признаки, пары, копии кадров, промежуточные облака) — не нужно
        deleteRec(img);
        deleteRec(mvg);
        deleteRec(mvg2);
        for (String sub : new String[]{"r", "r2", "r3", "r4"}) {
            File[] l = new File(work, sub).listFiles();
            if (l != null) for (File f : l) if (!f.getName().equals("poses.json")) deleteRec(f);
        }
        File[] l = work.listFiles((d, n) -> n.startsWith("out_") && n.endsWith(".txt"));
        if (l != null) for (File f : l) deleteRec(f);
        return r;
    }

    private String steps(double[] up) throws Exception {
        if (!new File(bin("SfM")).exists()) return "уточнение: в этой сборке нет программ расчёта";
        File[] all = kf.listFiles((d, n) -> n.startsWith("kf_") && n.endsWith(".ppm"));
        if (all == null || all.length < 20) return "уточнение: мало ключевых кадров (" + (all == null ? 0 : all.length) + ")";
        Arrays.sort(all);
        // длинная съёмка — каждый k-й кадр: расчёт положений растёт быстрее числа кадров
        final int every = (all.length + MAX_FRAMES - 1) / MAX_FRAMES;
        List<File> use = new ArrayList<>();
        for (int i = 0; i < all.length; i += every) use.add(all[i]);
        final int n = use.size();
        deleteRec(work);
        if (!img.mkdirs() || !mvg.mkdirs()) return "уточнение: не создать рабочую папку";
        log.append(String.format(Locale.US, "кадров %d, в расчёт %d%s\n", all.length, n, every > 1 ? " (каждый " + every + "-й)" : ""));
        // только цветные кадры (в kf/ рядом лежат карты глубины — расчёту они не нужны)
        for (File f : use) {
            File to = new File(img, f.getName());
            try {
                Files.createLink(to.toPath(), f.toPath());
            } catch (Throwable e) {
                Files.copy(f.toPath(), to.toPath());
            }
        }
        double[] k = intrinsics();
        if (k == null) return "уточнение: нет калибровки в keyframes.csv";
        String sfmData = new File(mvg, "sfm_data.json").getPath();
        step("положения по кадрам: признаки (1 из 4)");
        if (!run("SfMInit_ImageListing", "-i", img.getPath(), "-o", mvg.getPath(), "-k",
                String.format(Locale.US, "%.4f;0;%.4f;0;%.4f;%.4f;0;0;1", k[0], k[2], k[1], k[3]), "-c", "1", "-g", "1"))
            return stop("не составился список кадров");
        // пары: каждый кадр с 8 следующими (соседи по времени) + редкая сетка «все со всеми» — для замыкания круга
        File pairs = new File(work, "pairs.txt");
        int np = writePairs(pairs, n, 8, Math.max(4, n / 50));
        // SIFT с увеличением кадра (ULTRA): на кадрах 320×240 иначе ~40 точек на кадр и расчёт не сходится
        Map<Integer, double[]> poses = pass("SIFT", mvg, "r", "r2", sfmData, pairs, n, "");
        String used = "SIFT";
        if (poses == null) return stop("не посчитались признаки или сопоставления");
        // вторая попытка — признаки другого рода (AKAZE): на белом и глянцевом SIFT теряет связи между кадрами
        if (poses.size() < SECOND_TRY_BELOW * n && !cancelled && deadline - SystemClock.elapsedRealtime() > 120_000) {
            log.append(String.format(Locale.US, "по SIFT сошлось %d из %d — вторая попытка, признаки AKAZE\n", poses.size(), n));
            Map<Integer, double[]> p2 = pass("AKAZE_FLOAT", mvg2, "r3", "r4", sfmData, pairs, n, "вторая попытка, ");
            if (p2 != null && p2.size() > poses.size()) {
                poses = p2;
                used = "AKAZE";
            }
        }
        if (cancelled) return "уточнение: прервано";
        if (poses.size() < Math.max(20, n / 2))
            return String.format(Locale.US, "уточнение: по кадрам сошлось %d из %d — мало%s", poses.size(), n,
                    SystemClock.elapsedRealtime() > deadline ? " (вышло время)" : "");
        File pc = new File(work, "poses.csv");
        try (Writer w = new OutputStreamWriter(new FileOutputStream(pc), StandardCharsets.US_ASCII)) {
            for (Map.Entry<Integer, double[]> e : poses.entrySet()) {
                StringBuilder s = new StringBuilder().append(e.getKey());
                for (double v : e.getValue()) s.append(',').append(String.format(Locale.US, "%.9f", v));
                w.write(s.append('\n').toString());
            }
        }
        String head = String.format(Locale.US, "положения по кадрам: %d из %d (пар %d, признаки %s, %s)", poses.size(), n, np, used,
                elapsed());
        log.append(head).append('\n');
        step("глубина заново (4 из 4)");
        // своё время на глубину: по его истечении (или по «прервать») движок вернётся, не записав модель
        final long depthDeadline = SystemClock.elapsedRealtime() + DEPTH_BUDGET_MS;
        final java.util.concurrent.atomic.AtomicBoolean done = new java.util.concurrent.atomic.AtomicBoolean(false);
        Thread watchdog = new Thread(() -> {
            while (!done.get()) {
                if (cancelled || SystemClock.elapsedRealtime() > depthDeadline) {
                    LiveFusion.cancelRefine();
                    return;
                }
                SystemClock.sleep(500);
            }
        }, "refine-watchdog");
        watchdog.start();
        String r;
        long cpu0 = android.os.Process.getElapsedCpuTime(), t1 = SystemClock.elapsedRealtime();
        try {
            // 4 потока — как у живой глубины (на телефоне 4 быстрых ядра из 8)
            r = LiveFusion.refine(kf.getPath(), new File(dir, "live_log.txt").getPath(), pc.getPath(),
                    new File(dir, "refined_model.ply").getPath(), Math.min(4, threads), up,
                    (d, tot) -> note.say(String.format(Locale.US, "глубина заново (4 из 4): %d из %d кадров", d, tot)));
        } finally {
            done.set(true);
        }
        double wall = (SystemClock.elapsedRealtime() - t1) / 1000.0, cpu = (android.os.Process.getElapsedCpuTime() - cpu0) / 1000.0;
        synchronized (this) {
            log.append(String.format(Locale.US, "[глубина и сшивание: %.1f с, процессор %.1f с — в среднем ядер %.1f]\n", wall, cpu,
                    wall > 0 ? cpu / wall : 0));
        }
        return head + "; " + r;
    }

    private String stop(String why) {
        return "уточнение: " + (cancelled ? "прервано" : SystemClock.elapsedRealtime() > deadline ? "не уложилось во время (" + why + ")" : why);
    }

    /**
     * Одна попытка: признаки рода method в папку m, сопоставление по парам, проверка геометрией, общий расчёт и при
     * нужде пошаговый (в подпапки outG, outI). null — не дошло до расчёта (программа упала, прервали, вышло время).
     */
    private Map<Integer, double[]> pass(String method, File m, String outG, String outI, String sfmData, File pairs, int n,
                                        String tag) throws Exception {
        if (!m.isDirectory() && !m.mkdirs()) return null;
        if (!tag.isEmpty()) step("положения по кадрам: " + tag + "признаки (3 из 4)");
        if (!run("ComputeFeatures", "-i", sfmData, "-o", m.getPath(), "-m", method, "-p", "ULTRA", "-n", String.valueOf(threads)))
            return null;
        step("положения по кадрам: " + tag + "сопоставление (" + (tag.isEmpty() ? 2 : 3) + " из 4)");
        if (!run("ComputeMatches", "-i", sfmData, "-p", pairs.getPath(), "-o", new File(m, "matches.putative.bin").getPath(), "-n", "AUTO"))
            return null;
        if (!run("GeometricFilter", "-i", sfmData, "-m", new File(m, "matches.putative.bin").getPath(), "-g", "e", "-o",
                new File(m, "matches.e.bin").getPath()))
            return null;
        step("положения по кадрам: " + tag + "расчёт (3 из 4)");
        // общий расчёт быстрее; если он поставил не все кадры и время есть — пошаговый (медленнее, но надёжнее: на
        // прореженной миске общий поставил 41 из 122, пошаговый — все). Если связи между кадрами распались, пошаговый
        // кончается за секунды
        Map<Integer, double[]> poses = solve("GLOBAL", m, outG);
        if (poses.size() < 0.95 * n && !cancelled && deadline - SystemClock.elapsedRealtime() > 60_000) {
            log.append(String.format(Locale.US, "общий расчёт поставил %d из %d кадров — пошаговый\n", poses.size(), n));
            Map<Integer, double[]> p2 = solve("INCREMENTAL", m, outI);
            if (p2.size() > poses.size()) poses = p2;
        }
        return poses;
    }

    /** Расчёт положений (GLOBAL или INCREMENTAL) по сопоставлениям из m в подпапку out; положения по номеру кадра: R (9, мир→камера), центр (3). */
    private Map<Integer, double[]> solve(String how, File m, String out) throws Exception {
        Map<Integer, double[]> res = new TreeMap<>();
        File o = new File(work, out);
        if (!o.mkdirs() && !o.isDirectory()) return res;
        if (!run("SfM", "-s", how, "-i", new File(mvg, "sfm_data.json").getPath(), "-m", m.getPath(), "-M", "matches.e.bin",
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

    /**
     * Запустить программу расчёта. Вывод — в файл (в журнал — последние строки без полос прогресса).
     * Останавливается, если вышло время расчёта положений или уточнение прервали.
     */
    private boolean run(String tool, String... args) throws Exception {
        if (cancelled || SystemClock.elapsedRealtime() > deadline) return false;
        List<String> cmd = new ArrayList<>();
        cmd.add(bin(tool));
        cmd.addAll(Arrays.asList(args));
        File out = new File(work, "out_" + tool + ".txt");
        ProcessBuilder pb = new ProcessBuilder(cmd).directory(work).redirectErrorStream(true)
                .redirectOutput(ProcessBuilder.Redirect.to(out));
        pb.environment().put("TMPDIR", ctx.getCacheDir().getPath());
        pb.environment().put("LD_LIBRARY_PATH", ctx.getApplicationInfo().nativeLibraryDir);
        pb.environment().put("OMP_NUM_THREADS", String.valueOf(threads));   // все ядра (по умолчанию бывает одно)
        long t = SystemClock.elapsedRealtime();
        double cpu0 = childCpu();
        Process p = pb.start();
        current = p;
        boolean killed = false;
        try {
            while (!p.waitFor(1, TimeUnit.SECONDS)) {
                if (cancelled || SystemClock.elapsedRealtime() > deadline) {
                    p.destroy();
                    if (!p.waitFor(3, TimeUnit.SECONDS)) p.destroyForcibly();
                    killed = true;
                    break;
                }
            }
        } finally {
            current = null;
        }
        int code = killed ? -1 : p.exitValue();
        double wall = (SystemClock.elapsedRealtime() - t) / 1000.0, cpu = childCpu() - cpu0;
        synchronized (this) {
            log.append(String.format(Locale.US, "[%s: %s, %.1f с, процессор %.1f с — в среднем ядер %.1f]\n", tool,
                    killed ? (cancelled ? "прервано" : "остановлено — вышло время") : "код " + code, wall, cpu,
                    wall > 0 ? cpu / wall : 0));
        }
        for (String s : tail(out, 12)) log.append("  ").append(s).append('\n');
        persist();
        return !killed && code == 0;
    }

    /** Последние строки вывода программы — без полос прогресса. */
    private static List<String> tail(File f, int max) {
        List<String> res = new ArrayList<>();
        try (RandomAccessFile r = new RandomAccessFile(f, "r")) {
            long len = r.length(), from = Math.max(0, len - 16384);
            byte[] b = new byte[(int) (len - from)];
            r.seek(from);
            r.readFully(b);
            for (String s : new String(b, StandardCharsets.UTF_8).split("[\r\n]+")) {
                if (s.isEmpty() || s.matches("[\\s*|0-9%-]*")) continue;
                res.add(s.length() > 300 ? s.substring(0, 300) : s);
                if (res.size() > max) res.remove(0);
            }
        } catch (Throwable ignored) {
        }
        return res;
    }

    private static void deleteRec(File f) {
        File[] l = f.listFiles();
        if (l != null) for (File c : l) deleteRec(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }
}
