package ra.scan3d.probe;

import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.media.Image;
import android.os.Build;
import android.os.Handler;
import android.util.Size;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Executor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Общие помощники для опытов с камерой: открыть, проверить исправность, сессия, яркость, резкость, статистика. */
final class CamKit {

    final MainActivity a;
    final CameraManager cm;
    final Handler h;
    final Executor ex;

    CamKit(MainActivity a, Handler h) {
        this.a = a;
        this.cm = a.getSystemService(CameraManager.class);
        this.h = h;
        this.ex = h::post;
    }

    static final class Dev {
        volatile CameraDevice d;
        volatile String err;
        final AtomicBoolean disconnected = new AtomicBoolean(false);
    }

    Dev open(String id, String tag) throws InterruptedException {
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
                    if (dv.err == null) dv.err = "отключена системой";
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

    /** Открывается ли основная камера. Если нет — драйвер в сбое, дальнейшие опыты бессмысленны. */
    boolean healthy() throws InterruptedException {
        Dev d = open("0", "[проверка исправности] ");
        if (d == null) {
            a.log("");
            a.log("!!! ДРАЙВЕР КАМЕРЫ В СБОЕ: основная камера не открывается. Опыты остановлены.");
            a.log("!!! Служба камеры обычно перезапускается сама за полминуты. Если камера и потом не откроется — перезагрузите телефон.");
            return false;
        }
        d.d.close();
        Thread.sleep(300);
        a.quiet("[проверка исправности] камера 0 открывается — ок");
        return true;
    }

    CameraCaptureSession session(CameraDevice d, List<OutputConfiguration> outs, String tag) throws Exception {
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
        d.createCaptureSession(sc);
        if (!l.await(6, TimeUnit.SECONDS)) {
            a.log(tag + "сессия не создалась за 6 с");
            return null;
        }
        if (s[0] == null) a.log(tag + "сессия: " + err[0]);
        return s[0];
    }

    static void basic(CaptureRequest.Builder b) {
        b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
        b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
    }

    /** Средняя яркость центральной трети кадра (0..255). */
    static double centerLuma(Image im) {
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

    /** Резкость центра: разброс лапласиана яркости (чем больше, тем резче). */
    static double sharpness(Image im) {
        Image.Plane p = im.getPlanes()[0];
        ByteBuffer y = p.getBuffer();
        int rs = p.getRowStride(), ps = p.getPixelStride();
        int w = im.getWidth(), hh = im.getHeight();
        int lim = y.limit();
        double sum = 0, sum2 = 0;
        int n = 0;
        for (int r = Math.max(1, hh / 3); r < Math.min(hh - 1, 2 * hh / 3); r += 2) {
            for (int c = Math.max(1, w / 3); c < Math.min(w - 1, 2 * w / 3); c += 2) {
                int i0 = r * rs + c * ps;
                int iu = (r - 1) * rs + c * ps, id = (r + 1) * rs + c * ps;
                int il = r * rs + (c - 1) * ps, ir = r * rs + (c + 1) * ps;
                if (id >= lim || ir >= lim) continue;
                int lap = 4 * (y.get(i0) & 0xff) - (y.get(iu) & 0xff) - (y.get(id) & 0xff) - (y.get(il) & 0xff) - (y.get(ir) & 0xff);
                sum += lap;
                sum2 += (double) lap * lap;
                n++;
            }
        }
        if (n == 0) return 0;
        double m = sum / n;
        return sum2 / n - m * m;
    }

    static byte[] toJpeg(Image im) {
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

    static Size maxSize(Size[] sizes) {
        Size best = sizes[0];
        for (Size s : sizes) if ((long) s.getWidth() * s.getHeight() > (long) best.getWidth() * best.getHeight()) best = s;
        return best;
    }

    @SuppressWarnings("deprecation")
    static Map<String, ? extends CaptureResult> phys(TotalCaptureResult r) {
        if (Build.VERSION.SDK_INT >= 31) return r.getPhysicalCameraTotalResults();
        return r.getPhysicalCameraResults();
    }

    static CaptureResult.Key<?> findKey(CaptureResult r, String name) {
        for (CaptureResult.Key<?> k : r.getKeys()) if (k.getName().equals(name)) return k;
        return null;
    }

    static String val(CaptureResult r, CaptureResult.Key<?> k) {
        if (r == null || k == null) return "нет";
        try {
            return MainActivity.fmt(r.get(k));
        } catch (Throwable t) {
            return "ошибка " + t.getClass().getSimpleName();
        }
    }

    private static final Pattern NUM = Pattern.compile("-?\\d+(\\.\\d+)?");

    static Double firstNumber(String s) {
        if (s == null) return null;
        Matcher m = NUM.matcher(s);
        return m.find() ? Double.valueOf(m.group()) : null;
    }

    /** Все ключи производителя из ответа кадра — только в файл отчёта (их сотни). */
    void dumpVendorResult(String tag, CaptureResult r) {
        if (r == null) return;
        List<String> lines = new ArrayList<>();
        for (CaptureResult.Key<?> k : r.getKeys()) {
            String n = k.getName();
            if (n.startsWith("android.")) continue;
            String v = val(r, k);
            if (v.length() > 300) v = v.substring(0, 300) + " …(" + v.length() + ")";
            lines.add("    " + n + " = " + v);
        }
        Collections.sort(lines);
        a.quiet(tag + "ключи производителя в ответе кадра (" + lines.size() + "):");
        for (String l : lines) a.quiet(l);
        a.log(tag + "ключей производителя в ответе кадра: " + lines.size() + " (значения — в файле отчёта)");
    }

    static double median(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        return s.get(s.size() / 2);
    }

    static double maxAbs(List<Double> v) {
        double m = 0;
        for (double x : v) m = Math.max(m, Math.abs(x));
        return m;
    }

    /** Для каждого кадра первого потока — ближайший по времени кадр второго; разница в мс. */
    static List<Double> pairGaps(List<Long> t1, List<Long> t2) {
        List<Double> gaps = new ArrayList<>();
        for (long a1 : t1) {
            long best = Long.MAX_VALUE;
            for (long b : t2) if (Math.abs(a1 - b) < Math.abs(best)) best = a1 - b;
            if (best != Long.MAX_VALUE) gaps.add(best / 1e6);
        }
        return gaps;
    }

    static double fps(List<Long> t) {
        if (t.size() < 2) return 0;
        return (t.size() - 1) / ((t.get(t.size() - 1) - t.get(0)) / 1e9);
    }

    static String f1(double v) {
        return String.format(Locale.US, "%.1f", v);
    }
}
