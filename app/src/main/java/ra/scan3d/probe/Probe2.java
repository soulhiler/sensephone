package ra.scan3d.probe;

import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.DngCreator;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.SystemClock;
import android.util.Size;

import java.io.ByteArrayOutputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Executor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Тест 2:
 *  1) какие команды и ответы кадра понимают камеры 0, 2, 4, 5 (ищем карту глубины среди ключей MediaTek);
 *  2) два потока сразу (основная + широкоугольная) через логические камеры 5 и 4 — и насколько расходятся кадры пары;
 *  3) камеры 0 и 2 как два отдельных устройства одновременно;
 *  4) через сколько кадров срабатывает вспышка и можно ли чередовать её кадр через кадр;
 *  5) снимки RAW (DNG) с основной и широкоугольной.
 */
final class Probe2 {

    private final MainActivity a;
    private final CameraManager cm;
    private final Handler h;
    private final Executor ex;

    Probe2(MainActivity a, Handler h) {
        this.a = a;
        this.cm = a.getSystemService(CameraManager.class);
        this.h = h;
        this.ex = h::post;
    }

    void run() {
        a.section("ТЕСТ 2.1: КОМАНДЫ И ОТВЕТЫ КАДРА (ключи производителя)");
        a.log("Камера 5 (пара с картами глубины) — полный список ключей производителя; для 0, 2, 4 — только отличия от 5.");
        try {
            keysCompare();
        } catch (Throwable t) {
            a.log("ошибка: " + t);
        }

        a.section("ТЕСТ 2.2: ДВА ПОТОКА СРАЗУ ЧЕРЕЗ ЛОГИЧЕСКУЮ КАМЕРУ");
        for (String id : new String[]{"5", "4"}) {
            try {
                dual(id);
            } catch (Throwable t) {
                a.log("[" + id + "] исключение: " + t);
            }
        }

        a.section("ТЕСТ 2.3: КАМЕРЫ 0 И 2 КАК ДВА ОТДЕЛЬНЫХ УСТРОЙСТВА");
        try {
            concurrent("0", "2");
        } catch (Throwable t) {
            a.log("исключение: " + t);
        }

        a.section("ТЕСТ 2.4: ЗАДЕРЖКА И ЧЕРЕДОВАНИЕ ВСПЫШКИ");
        try {
            flash("0");
        } catch (Throwable t) {
            a.log("исключение: " + t);
        }

        a.section("ТЕСТ 2.5: СНИМКИ RAW (DNG)");
        for (String id : new String[]{"0", "2"}) {
            try {
                raw(id);
            } catch (Throwable t) {
                a.log("[" + id + "] исключение: " + t);
            }
        }
    }

    // ------------------------------------------------------------------ 2.1 ключи

    private static String keyName(Object k) {
        if (k instanceof CaptureRequest.Key) return ((CaptureRequest.Key<?>) k).getName();
        if (k instanceof CaptureResult.Key) return ((CaptureResult.Key<?>) k).getName();
        return String.valueOf(k);
    }

    /** [стандартных, список ключей производителя] */
    private static List<String> vendorNames(List<?> keys, int[] stdCount) {
        List<String> vendor = new ArrayList<>();
        int std = 0;
        if (keys != null) {
            for (Object k : keys) {
                String n = keyName(k);
                if (n.startsWith("android.")) std++;
                else vendor.add(n);
            }
        }
        Collections.sort(vendor);
        stdCount[0] = std;
        return vendor;
    }

    private static final String[] KEY_KINDS = {"Команды кадра", "Ответы кадра", "Ключи сессии", "Команды для физических камер"};

    private List<?> keysOf(CameraCharacteristics cc, int kind) {
        switch (kind) {
            case 0: return cc.getAvailableCaptureRequestKeys();
            case 1: return cc.getAvailableCaptureResultKeys();
            case 2: return cc.getAvailableSessionKeys();
            default: return cc.getAvailablePhysicalCameraRequestKeys();
        }
    }

    private void keysCompare() throws Exception {
        CameraCharacteristics c5 = cm.getCameraCharacteristics("5");
        List<List<String>> base = new ArrayList<>();
        a.log("== камера 5 ==");
        for (int k = 0; k < 4; k++) {
            int[] std = new int[1];
            List<String> v = vendorNames(keysOf(c5, k), std);
            base.add(v);
            a.log(KEY_KINDS[k] + ": стандартных " + std[0] + ", производителя " + v.size());
            for (String n : v) a.log("    " + n);
        }
        for (String id : new String[]{"0", "2", "4"}) {
            CameraCharacteristics cc = cm.getCameraCharacteristics(id);
            a.log("== камера " + id + " (отличия от камеры 5) ==");
            for (int k = 0; k < 4; k++) {
                int[] std = new int[1];
                List<String> v = vendorNames(keysOf(cc, k), std);
                List<String> plus = new ArrayList<>(v);
                plus.removeAll(base.get(k));
                List<String> minus = new ArrayList<>(base.get(k));
                minus.removeAll(v);
                a.log(KEY_KINDS[k] + ": стандартных " + std[0] + ", производителя " + v.size()
                        + "; есть только здесь " + plus.size() + ", нет здесь (есть у 5) " + minus.size());
                for (String n : plus) a.log("    + " + n);
                if (minus.size() <= 40) for (String n : minus) a.log("    − " + n);
            }
        }
    }

    // ------------------------------------------------------------------ общие помощники

    private static final class Dev {
        volatile CameraDevice d;
        volatile String err;
        final AtomicBoolean disconnected = new AtomicBoolean(false);
    }

    private Dev openDev(String id, String tag) throws InterruptedException {
        final Dev dv = new Dev();
        final CountDownLatch l = new CountDownLatch(1);
        final AtomicBoolean gaveUp = new AtomicBoolean(false);
        try {
            cm.openCamera(id, new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice d) {
                    if (gaveUp.get()) {
                        d.close();
                        return;
                    }
                    dv.d = d;
                    l.countDown();
                }

                @Override
                public void onDisconnected(CameraDevice d) {
                    dv.disconnected.set(true);
                    if (dv.err == null) dv.err = "отключена системой (другая камера вытеснила её)";
                    d.close();
                    l.countDown();
                }

                @Override
                public void onError(CameraDevice d, int e) {
                    dv.err = "ошибка " + e + " (1=занята, 2=лимит камер, 3=запрещена, 4=сбой устройства, 5=сбой службы)";
                    d.close();
                    l.countDown();
                }
            }, h);
        } catch (Throwable t) {
            a.log(tag + "открыть не дали: " + t);
            return null;
        }
        if (!l.await(6, TimeUnit.SECONDS)) {
            gaveUp.set(true);
            if (dv.d != null) dv.d.close();
            a.log(tag + "не открылась за 6 с");
            return null;
        }
        if (dv.d == null) {
            a.log(tag + "не открылась: " + dv.err);
            return null;
        }
        return dv;
    }

    private CameraCaptureSession session(CameraDevice d, List<OutputConfiguration> outs, String tag) throws Exception {
        final CountDownLatch l = new CountDownLatch(1);
        final CameraCaptureSession[] s = new CameraCaptureSession[1];
        final String[] err = new String[1];
        SessionConfiguration sc = new SessionConfiguration(SessionConfiguration.SESSION_REGULAR, outs, ex,
                new CameraCaptureSession.StateCallback() {
                    @Override
                    public void onConfigured(CameraCaptureSession ss) {
                        s[0] = ss;
                        l.countDown();
                    }

                    @Override
                    public void onConfigureFailed(CameraCaptureSession ss) {
                        err[0] = "конфигурация отклонена камерой";
                        l.countDown();
                    }
                });
        if (Build.VERSION.SDK_INT >= 31) {
            try {
                a.log(tag + "система заранее говорит, что такая сессия поддерживается: " + d.isSessionConfigurationSupported(sc));
            } catch (Throwable t) {
                a.log(tag + "предварительная проверка сессии недоступна: " + t.getClass().getSimpleName());
            }
        }
        d.createCaptureSession(sc);
        if (!l.await(6, TimeUnit.SECONDS)) {
            a.log(tag + "сессия не создалась за 6 с");
            return null;
        }
        if (s[0] == null) a.log(tag + "сессия: " + err[0]);
        return s[0];
    }

    private static void basic(CaptureRequest.Builder b) {
        b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
        b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
    }

    /** Средняя яркость центральной трети кадра. */
    private static double centerLuma(Image im) {
        Image.Plane p = im.getPlanes()[0];
        ByteBuffer y = p.getBuffer();
        int rs = p.getRowStride(), ps = p.getPixelStride();
        int w = im.getWidth(), hh = im.getHeight();
        long sum = 0;
        int n = 0;
        for (int r = hh / 3; r < 2 * hh / 3; r += 4) {
            for (int c = w / 3; c < 2 * w / 3; c += 4) {
                int idx = r * rs + c * ps;
                if (idx < y.limit()) {
                    sum += y.get(idx) & 0xff;
                    n++;
                }
            }
        }
        return n == 0 ? -1 : (double) sum / n;
    }

    private static byte[] toJpeg(Image im) {
        int w = im.getWidth(), hh = im.getHeight();
        byte[] nv21 = new byte[w * hh * 3 / 2];
        Image.Plane[] p = im.getPlanes();
        ByteBuffer y = p[0].getBuffer();
        int yrs = p[0].getRowStride(), yps = p[0].getPixelStride();
        int pos = 0;
        for (int r = 0; r < hh; r++) for (int c = 0; c < w; c++) nv21[pos++] = y.get(r * yrs + c * yps);
        ByteBuffer u = p[1].getBuffer(), v = p[2].getBuffer();
        int urs = p[1].getRowStride(), ups = p[1].getPixelStride();
        int vrs = p[2].getRowStride(), vps = p[2].getPixelStride();
        for (int r = 0; r < hh / 2; r++) {
            for (int c = 0; c < w / 2; c++) {
                nv21[pos++] = v.get(r * vrs + c * vps);
                nv21[pos++] = u.get(r * urs + c * ups);
            }
        }
        YuvImage yi = new YuvImage(nv21, ImageFormat.NV21, w, hh, null);
        ByteArrayOutputStream bos = new ByteArrayOutputStream();
        yi.compressToJpeg(new Rect(0, 0, w, hh), 90, bos);
        return bos.toByteArray();
    }

    private Size commonYuv(String id1, String id2) throws Exception {
        StreamConfigurationMap m1 = cm.getCameraCharacteristics(id1).get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        StreamConfigurationMap m2 = cm.getCameraCharacteristics(id2).get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        if (m1 == null || m2 == null) return new Size(1280, 960);
        List<Size> s2 = Arrays.asList(m2.getOutputSizes(ImageFormat.YUV_420_888));
        Size best = null;
        for (Size s : m1.getOutputSizes(ImageFormat.YUV_420_888)) {
            if (!s2.contains(s)) continue;
            if (s.getWidth() * 3 != s.getHeight() * 4) continue; // только 4:3 — общая область обеих матриц
            if (s.getWidth() > 1600) continue;
            if (best == null || s.getWidth() > best.getWidth()) best = s;
        }
        return best != null ? best : new Size(1280, 960);
    }

    @SuppressWarnings("deprecation")
    private static Map<String, ? extends CaptureResult> phys(TotalCaptureResult r) {
        if (Build.VERSION.SDK_INT >= 31) return r.getPhysicalCameraTotalResults();
        return r.getPhysicalCameraResults();
    }

    private static double median(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        return s.get(s.size() / 2);
    }

    private static double maxAbs(List<Double> v) {
        double m = 0;
        for (double x : v) m = Math.max(m, Math.abs(x));
        return m;
    }

    /** Для каждого кадра первого потока — ближайший по времени кадр второго; разница в мс. */
    private static List<Double> pairGaps(List<Long> t1, List<Long> t2) {
        List<Double> gaps = new ArrayList<>();
        for (long a1 : t1) {
            long best = Long.MAX_VALUE;
            for (long b : t2) if (Math.abs(a1 - b) < Math.abs(best)) best = a1 - b;
            if (best != Long.MAX_VALUE) gaps.add(best / 1e6);
        }
        return gaps;
    }

    private static double fps(List<Long> t) {
        if (t.size() < 2) return 0;
        return (t.size() - 1) / ((t.get(t.size() - 1) - t.get(0)) / 1e9);
    }

    private static String f1(double v) {
        return String.format(Locale.US, "%.1f", v);
    }

    // ------------------------------------------------------------------ 2.2 два потока через логическую камеру

    private void dual(String logicalId) throws Exception {
        final String tag = "[" + logicalId + "] ";
        CameraCharacteristics lc = cm.getCameraCharacteristics(logicalId);
        List<String> phys = new ArrayList<>(lc.getPhysicalCameraIds());
        Collections.sort(phys);
        if (phys.size() < 2) {
            a.log(tag + "внутри меньше двух физических камер: " + phys);
            return;
        }
        final String p1 = phys.get(0), p2 = phys.get(1);
        Size s = commonYuv(p1, p2);
        a.log(tag + "физические " + p1 + " и " + p2 + ", поток каждой " + s);

        Dev dv = openDev(logicalId, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader r1 = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.YUV_420_888, 4);
        final ImageReader r2 = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.YUV_420_888, 4);
        final List<Long> t1 = Collections.synchronizedList(new ArrayList<>());
        final List<Long> t2 = Collections.synchronizedList(new ArrayList<>());
        final AtomicBoolean grab = new AtomicBoolean(false);
        final byte[][] shot = new byte[2][];
        r1.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im == null) return;
            t1.add(im.getTimestamp());
            if (grab.get() && shot[0] == null) shot[0] = toJpeg(im);
            im.close();
        }, h);
        r2.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im == null) return;
            t2.add(im.getTimestamp());
            if (grab.get() && shot[1] == null) shot[1] = toJpeg(im);
            im.close();
        }, h);

        CameraCaptureSession ss = null;
        try {
            OutputConfiguration o1 = new OutputConfiguration(r1.getSurface());
            o1.setPhysicalCameraId(p1);
            OutputConfiguration o2 = new OutputConfiguration(r2.getSurface());
            o2.setPhysicalCameraId(p2);
            ss = session(dev, Arrays.asList(o1, o2), tag);
            if (ss == null) return;

            final List<Double> physGap = Collections.synchronizedList(new ArrayList<>());
            final TotalCaptureResult[] last = new TotalCaptureResult[1];
            final int[] failures = {0};
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(r1.getSurface());
            b.addTarget(r2.getSurface());
            basic(b);
            ss.setRepeatingRequest(b.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult res) {
                    last[0] = res;
                    Map<String, ? extends CaptureResult> pr = phys(res);
                    if (pr != null && pr.containsKey(p1) && pr.containsKey(p2)) {
                        Long a1 = pr.get(p1).get(CaptureResult.SENSOR_TIMESTAMP);
                        Long a2 = pr.get(p2).get(CaptureResult.SENSOR_TIMESTAMP);
                        if (a1 != null && a2 != null) physGap.add((a1 - a2) / 1e6);
                    }
                }

                @Override
                public void onCaptureFailed(CameraCaptureSession cs, CaptureRequest rq, android.hardware.camera2.CaptureFailure f) {
                    failures[0]++;
                }
            }, h);
            Thread.sleep(2000);
            grab.set(true);
            Thread.sleep(1500);
            ss.stopRepeating();
            Thread.sleep(300);

            List<Long> c1, c2;
            synchronized (t1) {
                c1 = new ArrayList<>(t1);
            }
            synchronized (t2) {
                c2 = new ArrayList<>(t2);
            }
            a.log(tag + "кадров: камера " + p1 + " — " + c1.size() + " (" + f1(fps(c1)) + " к/с), камера " + p2 + " — "
                    + c2.size() + " (" + f1(fps(c2)) + " к/с), сбоев кадра " + failures[0]);
            if (!c1.isEmpty() && !c2.isEmpty()) {
                List<Double> g = pairGaps(c1, c2);
                a.log(tag + "РАСХОЖДЕНИЕ кадров пары по меткам изображений: медиана " + f1(median(g)) + " мс, максимум "
                        + f1(maxAbs(g)) + " мс");
            }
            List<Double> pg;
            synchronized (physGap) {
                pg = new ArrayList<>(physGap);
            }
            if (!pg.isEmpty()) {
                a.log(tag + "РАСХОЖДЕНИЕ по меткам физических камер в одном запросе: медиана " + f1(median(pg))
                        + " мс, максимум " + f1(maxAbs(pg)) + " мс, запросов " + pg.size());
            } else {
                a.log(tag + "метки физических камер в ответах не пришли");
            }
            if (last[0] != null) {
                Map<String, ? extends CaptureResult> pr = phys(last[0]);
                if (pr != null) {
                    for (Map.Entry<String, ? extends CaptureResult> e : pr.entrySet()) {
                        CaptureResult r = e.getValue();
                        a.log(tag + "физ. " + e.getKey() + ": фокусное " + r.get(CaptureResult.LENS_FOCAL_LENGTH)
                                + ", калибровка " + MainActivity.fmt(r.get(CaptureResult.LENS_INTRINSIC_CALIBRATION))
                                + ", дисторсия " + MainActivity.fmt(r.get(CaptureResult.LENS_DISTORTION))
                                + ", положение " + MainActivity.fmt(r.get(CaptureResult.LENS_POSE_TRANSLATION))
                                + ", поворот " + MainActivity.fmt(r.get(CaptureResult.LENS_POSE_ROTATION))
                                + ", выдержка " + r.get(CaptureResult.SENSOR_EXPOSURE_TIME)
                                + ", ISO " + r.get(CaptureResult.SENSOR_SENSITIVITY));
                    }
                }
                a.log(tag + "ключи производителя в ответе кадра (значения):");
                List<String> lines = new ArrayList<>();
                for (CaptureResult.Key<?> k : last[0].getKeys()) {
                    String n = k.getName();
                    if (n.startsWith("android.")) continue;
                    Object v;
                    try {
                        v = last[0].get(k);
                    } catch (Throwable t) {
                        v = "ошибка " + t.getClass().getSimpleName();
                    }
                    String val = MainActivity.fmt(v);
                    if (val.length() > 300) val = val.substring(0, 300) + " …(" + val.length() + ")";
                    lines.add("    " + n + " = " + val);
                }
                Collections.sort(lines);
                for (String l : lines) a.log(l);
            }
            for (int i = 0; i < 2; i++) {
                String pid = i == 0 ? p1 : p2;
                if (shot[i] != null) {
                    String name = "pair" + logicalId + "_cam" + pid + "_" + MainActivity.stamp() + ".jpg";
                    a.log(tag + "кадр пары с камеры " + pid + (a.savePicture(name, "image/jpeg", shot[i]) ? " сохранён: " + name : " не сохранён"));
                }
            }
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            dev.close();
            Thread.sleep(400);
            r1.close();
            r2.close();
        }
    }

    // ------------------------------------------------------------------ 2.3 два отдельных устройства

    private void concurrent(String idA, String idB) throws Exception {
        if (Build.VERSION.SDK_INT >= 30) {
            Set<Set<String>> sets = cm.getConcurrentCameraIds();
            a.log("Наборы камер, которые система официально разрешает включать одновременно: " + sets);
        }
        Dev da = openDev(idA, "[" + idA + "] ");
        if (da == null) return;
        Dev db = openDev(idB, "[" + idB + "] ");
        if (db == null) {
            a.log("Вторая камера не открылась, пока открыта первая.");
            da.d.close();
            return;
        }
        Thread.sleep(300); // дать системе сообщить, если вторая камера вытеснила первую
        if (da.disconnected.get()) {
            a.log("Открытие камеры " + idB + " вытеснило камеру " + idA + " — одновременно две нельзя.");
            db.d.close();
            return;
        }
        a.log("Обе камеры открыты одновременно. Пробую потоки с обеих.");
        Size s = new Size(640, 480);
        final ImageReader ra = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.YUV_420_888, 3);
        final ImageReader rb = ImageReader.newInstance(s.getWidth(), s.getHeight(), ImageFormat.YUV_420_888, 3);
        final List<Long> ta = Collections.synchronizedList(new ArrayList<>());
        final List<Long> tb = Collections.synchronizedList(new ArrayList<>());
        ra.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im != null) {
                ta.add(im.getTimestamp());
                im.close();
            }
        }, h);
        rb.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im != null) {
                tb.add(im.getTimestamp());
                im.close();
            }
        }, h);
        CameraCaptureSession sa = null, sb = null;
        try {
            sa = session(da.d, Collections.singletonList(new OutputConfiguration(ra.getSurface())), "[" + idA + "] ");
            sb = session(db.d, Collections.singletonList(new OutputConfiguration(rb.getSurface())), "[" + idB + "] ");
            if (sa == null || sb == null) return;
            CaptureRequest.Builder ba = da.d.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            ba.addTarget(ra.getSurface());
            basic(ba);
            CaptureRequest.Builder bb = db.d.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            bb.addTarget(rb.getSurface());
            basic(bb);
            sa.setRepeatingRequest(ba.build(), null, h);
            sb.setRepeatingRequest(bb.build(), null, h);
            Thread.sleep(2500);
            sa.stopRepeating();
            sb.stopRepeating();
            Thread.sleep(300);
            List<Long> ca, cb;
            synchronized (ta) {
                ca = new ArrayList<>(ta);
            }
            synchronized (tb) {
                cb = new ArrayList<>(tb);
            }
            a.log("Кадров: камера " + idA + " — " + ca.size() + " (" + f1(fps(ca)) + " к/с), камера " + idB + " — " + cb.size()
                    + " (" + f1(fps(cb)) + " к/с)");
            if (!ca.isEmpty() && !cb.isEmpty()) {
                List<Double> g = pairGaps(ca, cb);
                a.log("Расхождение ближайших кадров: медиана " + f1(median(g)) + " мс, максимум " + f1(maxAbs(g)) + " мс");
            }
        } finally {
            try {
                if (sa != null) sa.close();
            } catch (Throwable ignored) {
            }
            try {
                if (sb != null) sb.close();
            } catch (Throwable ignored) {
            }
            da.d.close();
            db.d.close();
            Thread.sleep(400);
            ra.close();
            rb.close();
        }
    }

    // ------------------------------------------------------------------ 2.4 вспышка

    private static final class Res {
        final long ts;
        final long frame;
        final boolean on;
        final int state;

        Res(long ts, long frame, boolean on, int state) {
            this.ts = ts;
            this.frame = frame;
            this.on = on;
            this.state = state;
        }
    }

    private void flash(String id) throws Exception {
        final String tag = "[" + id + "] ";
        a.log("Экспозиция зафиксирована вручную (8 мс, ISO 400), чтобы менялась только подсветка. "
                + "Камера должна смотреть на предмет или стену в 30–60 см.");
        Dev dv = openDev(id, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader r = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 4);
        final Map<Long, Double> luma = Collections.synchronizedMap(new java.util.HashMap<>());
        r.setOnImageAvailableListener(rd -> {
            Image im = rd.acquireNextImage();
            if (im == null) return;
            luma.put(im.getTimestamp(), centerLuma(im));
            im.close();
        }, h);
        final List<Res> results = Collections.synchronizedList(new ArrayList<>());
        CameraCaptureSession.CaptureCallback cb = new CameraCaptureSession.CaptureCallback() {
            @Override
            public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult res) {
                Long ts = res.get(CaptureResult.SENSOR_TIMESTAMP);
                Integer st = res.get(CaptureResult.FLASH_STATE);
                results.add(new Res(ts == null ? 0 : ts, res.getFrameNumber(), "ON".equals(rq.getTag()), st == null ? -1 : st));
            }
        };
        CameraCaptureSession ss = null;
        List<long[]> switches = new ArrayList<>(); // [время команды, 1=вкл / 0=выкл]
        try {
            ss = session(dev, Collections.singletonList(new OutputConfiguration(r.getSurface())), tag);
            if (ss == null) return;
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(r.getSurface());
            b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
            b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_OFF);
            b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, 8_000_000L);
            b.set(CaptureRequest.SENSOR_SENSITIVITY, 400);
            b.set(CaptureRequest.SENSOR_FRAME_DURATION, 33_333_333L);
            b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            b.set(CaptureRequest.CONTROL_AWB_LOCK, true);
            b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
            b.set(CaptureRequest.FLASH_MODE, CaptureRequest.FLASH_MODE_OFF);
            b.setTag("OFF");
            CaptureRequest off = b.build();
            b.set(CaptureRequest.FLASH_MODE, CaptureRequest.FLASH_MODE_TORCH);
            b.setTag("ON");
            CaptureRequest on = b.build();

            ss.setRepeatingRequest(off, cb, h);
            Thread.sleep(1200);
            for (int c = 0; c < 2; c++) {
                switches.add(new long[]{SystemClock.elapsedRealtimeNanos(), 1});
                ss.setRepeatingRequest(on, cb, h);
                Thread.sleep(1200);
                switches.add(new long[]{SystemClock.elapsedRealtimeNanos(), 0});
                ss.setRepeatingRequest(off, cb, h);
                Thread.sleep(1200);
            }
            // пакет: команды кадр через кадр
            ss.stopRepeating();
            Thread.sleep(400);
            final long burstStart = SystemClock.elapsedRealtimeNanos();
            List<CaptureRequest> burst = new ArrayList<>();
            for (int i = 0; i < 8; i++) {
                burst.add(off);
                burst.add(on);
            }
            ss.captureBurst(burst, cb, h);
            Thread.sleep(2000);
            ss.setRepeatingRequest(off, cb, h);
            Thread.sleep(400);
            ss.stopRepeating();
            Thread.sleep(300);

            List<Res> rs;
            synchronized (results) {
                rs = new ArrayList<>(results);
            }
            Collections.sort(rs, (x, y) -> Long.compare(x.ts, y.ts));
            // уровни яркости
            List<Double> offL = new ArrayList<>(), onL = new ArrayList<>();
            for (Res x : rs) {
                Double l = luma.get(x.ts);
                if (l == null || x.ts >= burstStart) continue;
                (x.on ? onL : offL).add(l);
            }
            double offMed = median(offL);
            List<Double> onTail = onL.size() > 6 ? onL.subList(onL.size() / 2, onL.size()) : onL;
            double onMed = median(onTail);
            a.log(tag + "яркость центра: без вспышки " + f1(offMed) + ", со вспышкой " + f1(onMed) + " (из 255)");
            if (!Double.isNaN(offMed) && !Double.isNaN(onMed) && onMed - offMed < 8) {
                a.log(tag + "ВНИМАНИЕ: разница мала — предмет далеко или вокруг слишком светло; выводы о задержке ненадёжны.");
            }
            double thr = (offMed + onMed) / 2;

            for (long[] sw : switches) {
                boolean toOn = sw[1] == 1;
                int firstCmd = -1;
                for (int i = 0; i < rs.size(); i++) {
                    if (rs.get(i).ts > sw[0] - 200_000_000L && rs.get(i).on == toOn && rs.get(i).ts < burstStart) {
                        // первый кадр, снятый уже по новой команде
                        if (i > 0 && rs.get(i - 1).on != toOn) {
                            firstCmd = i;
                            break;
                        }
                    }
                }
                if (firstCmd < 0) {
                    a.log(tag + (toOn ? "включение" : "выключение") + ": не нашёл кадр смены команды");
                    continue;
                }
                int firstLight = -1, firstState = -1;
                for (int i = firstCmd; i < rs.size() && i < firstCmd + 30; i++) {
                    Double l = luma.get(rs.get(i).ts);
                    if (firstLight < 0 && l != null && (toOn ? l > thr : l < thr)) firstLight = i;
                    if (firstState < 0 && (toOn ? rs.get(i).state == 3 : rs.get(i).state != 3)) firstState = i;
                }
                String light = firstLight < 0 ? "не дождался" : (firstLight - firstCmd) + " кадр(ов) после смены команды, "
                        + f1((rs.get(firstLight).ts - sw[0]) / 1e6) + " мс от вызова";
                String state = firstState < 0 ? "не менялось" : (firstState - firstCmd) + " кадр(ов)";
                a.log(tag + (toOn ? "ВКЛЮЧЕНИЕ" : "ВЫКЛЮЧЕНИЕ") + ": свет на кадре — " + light + "; состояние вспышки в ответе — " + state);
            }

            StringBuilder sb = new StringBuilder(tag + "пакет «кадр без / кадр со вспышкой»: ");
            int shown = 0;
            for (Res x : rs) {
                if (x.ts < burstStart) continue;
                Double l = luma.get(x.ts);
                sb.append(x.on ? "ВКЛ:" : "выкл:").append(l == null ? "?" : String.valueOf(Math.round(l)))
                        .append(x.state == 3 ? "*" : "").append("  ");
                if (++shown >= 20) break;
            }
            a.log(sb.toString());
            a.log(tag + "(* = камера сообщает, что вспышка горела; если яркость не скачет через кадр — чередовать кадр через кадр нельзя)");
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            dev.close(); // закрытие камеры гасит вспышку
            Thread.sleep(400);
            r.close();
        }
    }

    // ------------------------------------------------------------------ 2.5 RAW

    private void raw(String id) throws Exception {
        final String tag = "[" + id + "] ";
        final CameraCharacteristics cc = cm.getCameraCharacteristics(id);
        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Size[] rawSizes = map == null ? null : map.getOutputSizes(ImageFormat.RAW_SENSOR);
        if (rawSizes == null || rawSizes.length == 0) {
            a.log(tag + "RAW нет");
            return;
        }
        Size rsz = rawSizes[0];
        for (Size s : rawSizes) if ((long) s.getWidth() * s.getHeight() > (long) rsz.getWidth() * rsz.getHeight()) rsz = s;
        Dev dv = openDev(id, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader prev = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 3);
        final ImageReader rawR = ImageReader.newInstance(rsz.getWidth(), rsz.getHeight(), ImageFormat.RAW_SENSOR, 2);
        prev.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im != null) im.close();
        }, h);
        final Image[] rawImg = new Image[1];
        final CountDownLatch imgL = new CountDownLatch(1);
        rawR.setOnImageAvailableListener(r -> {
            Image im = r.acquireNextImage();
            if (im == null) return;
            if (rawImg[0] == null) {
                rawImg[0] = im;
                imgL.countDown();
            } else {
                im.close();
            }
        }, h);
        CameraCaptureSession ss = null;
        try {
            ss = session(dev, Arrays.asList(new OutputConfiguration(prev.getSurface()), new OutputConfiguration(rawR.getSurface())), tag);
            if (ss == null) return;
            CaptureRequest.Builder pb = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            pb.addTarget(prev.getSurface());
            basic(pb);
            ss.setRepeatingRequest(pb.build(), null, h);
            Thread.sleep(1500);
            final TotalCaptureResult[] res = new TotalCaptureResult[1];
            final CountDownLatch resL = new CountDownLatch(1);
            CaptureRequest.Builder sb = dev.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            sb.addTarget(rawR.getSurface());
            basic(sb);
            int[] ois = cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION);
            if (ois != null) for (int m : ois) if (m == 0) sb.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, 0);
            ss.capture(sb.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult r) {
                    res[0] = r;
                    resL.countDown();
                }
            }, h);
            boolean okImg = imgL.await(6, TimeUnit.SECONDS);
            boolean okRes = resL.await(6, TimeUnit.SECONDS);
            ss.stopRepeating();
            if (!okImg || !okRes) {
                a.log(tag + "RAW не пришёл (кадр " + okImg + ", ответ " + okRes + ")");
                return;
            }
            String name = "raw_cam" + id + "_" + MainActivity.stamp() + ".dng";
            try (OutputStream os = a.openPicture(name, "image/x-adobe-dng")) {
                DngCreator dng = new DngCreator(cc, res[0]);
                dng.writeImage(os, rawImg[0]);
                dng.close();
                a.log(tag + "RAW " + rsz + " сохранён: Pictures/Scan3DProbe/" + name);
            } catch (Throwable t) {
                a.log(tag + "DNG не записан: " + t);
            }
            CaptureResult r = res[0];
            a.log(tag + "выдержка " + r.get(CaptureResult.SENSOR_EXPOSURE_TIME) + " нс, ISO " + r.get(CaptureResult.SENSOR_SENSITIVITY)
                    + ", уровень чёрного " + MainActivity.fmt(r.get(CaptureResult.SENSOR_DYNAMIC_BLACK_LEVEL))
                    + ", уровень белого " + r.get(CaptureResult.SENSOR_DYNAMIC_WHITE_LEVEL)
                    + ", модель шума " + MainActivity.fmt(r.get(CaptureResult.SENSOR_NOISE_PROFILE))
                    + ", стабилизатор " + r.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE));
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            if (rawImg[0] != null) rawImg[0].close();
            dev.close();
            Thread.sleep(400);
            prev.close();
            rawR.close();
        }
    }
}
