package ra.scan3d.probe;

import android.graphics.ImageFormat;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.DngCreator;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.SystemClock;
import android.util.Size;

import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

import static ra.scan3d.probe.CamKit.f1;

/**
 * Надёжные опыты — каждая камера открывается по одной, как в первом обзоре, который проходил без сбоев.
 * 3.1 вспышка: задержка и чередование; 3.2 фокус как дальномер; 3.3 RAW; 3.4 пара по очереди; 3.5 ступени фонарика.
 * Перед каждым опытом и после него — проверка, что камера открывается; при сбое опыты останавливаются.
 */
final class Probe3 {

    interface Step {
        void run() throws Exception;
    }

    private final MainActivity a;
    private final CamKit k;

    Probe3(MainActivity a, Handler h) {
        this.a = a;
        this.k = new CamKit(a, h);
    }

    void run() throws InterruptedException {
        a.log("Телефон неподвижно, камерой на предмет или стену в 30–60 см, в комнате не слишком светло. Около минуты.");
        if (!k.healthy()) return;
        if (!step("3.1 ВСПЫШКА: ЗАДЕРЖКА И ЧЕРЕДОВАНИЕ", () -> flash("0"))) return;
        if (!step("3.2 ФОКУС КАК ДАЛЬНОМЕР", () -> focus("0"))) return;
        if (!step("3.3 СНИМКИ RAW (DNG)", () -> {
            raw("0");
            raw("2");
        })) return;
        if (!step("3.4 ПАРА ПО ОЧЕРЕДИ: ОСНОВНАЯ, ЗАТЕМ ШИРОКОУГОЛЬНАЯ", this::sequential)) return;
        step("3.5 ФОНАРИК: СТУПЕНИ ЯРКОСТИ (камера закрыта)", a::torchLevels);
    }

    private boolean step(String name, Step s) throws InterruptedException {
        a.section(name);
        try {
            s.run();
        } catch (Throwable t) {
            a.log("исключение: " + t);
        }
        a.saveReport(false);
        return k.healthy();
    }

    // ------------------------------------------------------------------ 3.1 вспышка

    private static final class Res {
        final long ts;
        final boolean on;
        final int state;

        Res(long ts, boolean on, int state) {
            this.ts = ts;
            this.on = on;
            this.state = state;
        }
    }

    private void flash(String id) throws Exception {
        final String tag = "[" + id + "] ";
        a.log("Экспозиция зафиксирована вручную (8 мс, ISO 400), чтобы менялась только подсветка.");
        CamKit.Dev dv = k.open(id, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader r = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 4);
        final Map<Long, Double> luma = Collections.synchronizedMap(new HashMap<>());
        r.setOnImageAvailableListener(rd -> {
            Image im = null;
            try {
                im = rd.acquireNextImage();
                if (im != null) luma.put(im.getTimestamp(), CamKit.centerLuma(im));
            } catch (Throwable ignored) {
            } finally {
                if (im != null) im.close();
            }
        }, k.h);
        final List<Res> results = Collections.synchronizedList(new ArrayList<>());
        final CaptureResult[] lastRes = new CaptureResult[1];
        CameraCaptureSession.CaptureCallback cb = new CameraCaptureSession.CaptureCallback() {
            @Override
            public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult res) {
                try {
                    Long ts = res.get(CaptureResult.SENSOR_TIMESTAMP);
                    Integer st = res.get(CaptureResult.FLASH_STATE);
                    results.add(new Res(ts == null ? 0 : ts, "ON".equals(rq.getTag()), st == null ? -1 : st));
                    if ("ON".equals(rq.getTag())) lastRes[0] = res;
                } catch (Throwable ignored) {
                }
            }
        };
        CameraCaptureSession ss = null;
        List<long[]> switches = new ArrayList<>();
        try {
            ss = k.session(dev, Collections.singletonList(new OutputConfiguration(r.getSurface())), tag);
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

            ss.setRepeatingRequest(off, cb, k.h);
            Thread.sleep(1200);
            for (int c = 0; c < 2; c++) {
                switches.add(new long[]{SystemClock.elapsedRealtimeNanos(), 1});
                ss.setRepeatingRequest(on, cb, k.h);
                Thread.sleep(1200);
                switches.add(new long[]{SystemClock.elapsedRealtimeNanos(), 0});
                ss.setRepeatingRequest(off, cb, k.h);
                Thread.sleep(1200);
            }
            ss.stopRepeating();
            Thread.sleep(400);
            final long burstStart = SystemClock.elapsedRealtimeNanos();
            List<CaptureRequest> burst = new ArrayList<>();
            for (int i = 0; i < 8; i++) {
                burst.add(off);
                burst.add(on);
            }
            ss.captureBurst(burst, cb, k.h);
            Thread.sleep(2000);
            ss.setRepeatingRequest(off, cb, k.h);
            Thread.sleep(400);
            ss.stopRepeating();
            Thread.sleep(300);

            List<Res> rs;
            synchronized (results) {
                rs = new ArrayList<>(results);
            }
            Collections.sort(rs, (x, y) -> Long.compare(x.ts, y.ts));
            List<Double> offL = new ArrayList<>(), onL = new ArrayList<>();
            for (Res x : rs) {
                Double l = luma.get(x.ts);
                if (l == null || x.ts >= burstStart) continue;
                (x.on ? onL : offL).add(l);
            }
            double offMed = CamKit.median(offL);
            List<Double> onTail = onL.size() > 6 ? onL.subList(onL.size() / 2, onL.size()) : onL;
            double onMed = CamKit.median(onTail);
            a.log(tag + "яркость центра: без вспышки " + f1(offMed) + ", со вспышкой " + f1(onMed) + " (из 255)");
            if (!Double.isNaN(offMed) && !Double.isNaN(onMed) && onMed - offMed < 8) {
                a.log(tag + "ВНИМАНИЕ: разница мала — предмет далеко или вокруг слишком светло; выводы о задержке ненадёжны.");
            }
            double thr = (offMed + onMed) / 2;
            for (long[] sw : switches) {
                boolean toOn = sw[1] == 1;
                int firstCmd = -1;
                for (int i = 1; i < rs.size(); i++) {
                    Res x = rs.get(i);
                    if (x.ts > sw[0] - 200_000_000L && x.ts < burstStart && x.on == toOn && rs.get(i - 1).on != toOn) {
                        firstCmd = i;
                        break;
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
                a.log(tag + (toOn ? "ВКЛЮЧЕНИЕ" : "ВЫКЛЮЧЕНИЕ") + ": свет на кадре — " + light + "; камера сообщает о вспышке через " + state);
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
            if (lastRes[0] != null) {
                CaptureResult.Key<?> cr = CamKit.findKey(lastRes[0], "com.mediatek.flashfeature.customizedResult");
                a.log(tag + "ответ MediaTek о вспышке (customizedResult) при включённом фонаре: " + CamKit.val(lastRes[0], cr));
            }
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

    // ------------------------------------------------------------------ 3.2 фокус

    private static String cmOf(double d) {
        return d <= 0.01 ? "бесконечность" : String.format(Locale.US, "%.0f см", 100.0 / d);
    }

    /** Ожидаемое положение мотора по заводской записи afInfo: 10 см → 700, 10 м → 397 (линейно по диоптриям). */
    private static double dacPred(double d) {
        return 397 + (700 - 397) * (d - 0.1) / (10 - 0.1);
    }

    private void focus(String id) throws Exception {
        final String tag = "[" + id + "] ";
        CameraCharacteristics cc = k.cm.getCameraCharacteristics(id);
        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Size ys = new Size(1280, 960);
        if (map != null && !Arrays.asList(map.getOutputSizes(ImageFormat.YUV_420_888)).contains(ys)) ys = new Size(640, 480);
        CamKit.Dev dv = k.open(id, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader r = ImageReader.newInstance(ys.getWidth(), ys.getHeight(), ImageFormat.YUV_420_888, 3);
        final Map<Long, Double> sharp = Collections.synchronizedMap(new HashMap<>());
        r.setOnImageAvailableListener(rd -> {
            Image im = null;
            try {
                im = rd.acquireNextImage();
                if (im != null) sharp.put(im.getTimestamp(), CamKit.sharpness(im));
            } catch (Throwable ignored) {
            } finally {
                if (im != null) im.close();
            }
        }, k.h);
        final TotalCaptureResult[] last = new TotalCaptureResult[1];
        CameraCaptureSession.CaptureCallback cb = new CameraCaptureSession.CaptureCallback() {
            @Override
            public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult res) {
                last[0] = res;
            }
        };
        CameraCaptureSession ss = null;
        try {
            ss = k.session(dev, Collections.singletonList(new OutputConfiguration(r.getSurface())), tag);
            if (ss == null) return;
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(r.getSurface());
            CamKit.basic(b);
            ss.setRepeatingRequest(b.build(), cb, k.h);
            Thread.sleep(2500);
            TotalCaptureResult rr = last[0];
            CaptureResult.Key<?> dacKey = rr == null ? null : CamKit.findKey(rr, "com.xiaomi.factoryinfo.afDac");
            CaptureResult.Key<?> tempKey = rr == null ? null : CamKit.findKey(rr, "com.xiaomi.factoryinfo.afTemperature");
            if (rr != null) {
                Float fd = rr.get(CaptureResult.LENS_FOCUS_DISTANCE);
                a.log(tag + "АВТОФОКУС выбрал: " + fd + " дптр (" + (fd == null ? "?" : cmOf(fd)) + "), мотор afDac = "
                        + CamKit.val(rr, dacKey) + ", температура мотора = " + CamKit.val(rr, tempKey)
                        + ", состояние AF = " + rr.get(CaptureResult.CONTROL_AF_STATE));
                if (fd != null) {
                    a.log(tag + "по заводской записи afInfo при " + f1(fd) + " дптр мотор должен стоять около " + Math.round(dacPred(fd)));
                }
                k.dumpVendorResult(tag, rr);
            }

            a.log(tag + "ПРОГОН ФОКУСА вручную: заказ → что сообщила камера → мотор → резкость центра");
            b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
            double[] ds = {0.0, 0.25, 0.5, 1, 2, 3, 4, 5, 6.67, 8, 10};
            double bestSharp = -1, bestD = -1;
            for (double d : ds) {
                b.set(CaptureRequest.LENS_FOCUS_DISTANCE, (float) d);
                ss.setRepeatingRequest(b.build(), cb, k.h);
                Thread.sleep(450);
                TotalCaptureResult q = last[0];
                if (q == null) continue;
                Long ts = q.get(CaptureResult.SENSOR_TIMESTAMP);
                Double sh = ts == null ? null : sharp.get(ts);
                if (sh == null) {
                    // кадр с ровно этой меткой мог ещё не обработаться — берём самый свежий
                    long best = Long.MIN_VALUE;
                    synchronized (sharp) {
                        for (Map.Entry<Long, Double> e : sharp.entrySet()) if (e.getKey() > best) {
                            best = e.getKey();
                            sh = e.getValue();
                        }
                    }
                }
                String dac = CamKit.val(q, dacKey);
                a.log(String.format(Locale.US, "%s  заказ %5.2f дптр (%s) → камера %s дптр, линза %s → мотор %s (по afInfo ~%d) → резкость %s",
                        tag, d, cmOf(d), q.get(CaptureResult.LENS_FOCUS_DISTANCE),
                        Integer.valueOf(0).equals(q.get(CaptureResult.LENS_STATE)) ? "стоит" : "движется",
                        dac, Math.round(dacPred(d)), sh == null ? "?" : String.format(Locale.US, "%.0f", sh)));
                Float actual = q.get(CaptureResult.LENS_FOCUS_DISTANCE);
                if (sh != null && sh > bestSharp) {
                    bestSharp = sh;
                    bestD = actual != null ? actual : d; // где линза стояла на самом деле, а не что заказано
                }
            }
            if (bestD >= 0) {
                a.log(tag + "РЕЗЧЕ ВСЕГО, когда линза стояла на " + f1(bestD) + " дптр → предмет в центре примерно на расстоянии " + cmOf(bestD)
                        + " (грубо: шаг прогона крупный)");
            }
            ss.stopRepeating();
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            dev.close();
            Thread.sleep(400);
            r.close();
        }
    }

    // ------------------------------------------------------------------ 3.3 RAW

    private void raw(String id) throws Exception {
        final String tag = "[" + id + "] ";
        final CameraCharacteristics cc = k.cm.getCameraCharacteristics(id);
        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Size[] rawSizes = map == null ? null : map.getOutputSizes(ImageFormat.RAW_SENSOR);
        if (rawSizes == null || rawSizes.length == 0) {
            a.log(tag + "RAW нет");
            return;
        }
        Size rsz = CamKit.maxSize(rawSizes);
        CamKit.Dev dv = k.open(id, tag);
        if (dv == null) return;
        final CameraDevice dev = dv.d;
        final ImageReader prev = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 3);
        final ImageReader rawR = ImageReader.newInstance(rsz.getWidth(), rsz.getHeight(), ImageFormat.RAW_SENSOR, 2);
        prev.setOnImageAvailableListener(rd -> {
            try {
                Image im = rd.acquireNextImage();
                if (im != null) im.close();
            } catch (Throwable ignored) {
            }
        }, k.h);
        final Image[] rawImg = new Image[1];
        final CountDownLatch imgL = new CountDownLatch(1);
        rawR.setOnImageAvailableListener(rd -> {
            try {
                Image im = rd.acquireNextImage();
                if (im == null) return;
                if (rawImg[0] == null) {
                    rawImg[0] = im;
                    imgL.countDown();
                } else {
                    im.close();
                }
            } catch (Throwable ignored) {
            }
        }, k.h);
        CameraCaptureSession ss = null;
        try {
            ss = k.session(dev, Arrays.asList(new OutputConfiguration(prev.getSurface()), new OutputConfiguration(rawR.getSurface())), tag);
            if (ss == null) return;
            CaptureRequest.Builder pb = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            pb.addTarget(prev.getSurface());
            CamKit.basic(pb);
            ss.setRepeatingRequest(pb.build(), null, k.h);
            Thread.sleep(1500);
            final TotalCaptureResult[] res = new TotalCaptureResult[1];
            final CountDownLatch resL = new CountDownLatch(1);
            CaptureRequest.Builder sb = dev.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            sb.addTarget(rawR.getSurface());
            CamKit.basic(sb);
            int[] ois = cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION);
            if (ois != null) for (int m : ois) if (m == 0) sb.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, 0);
            ss.capture(sb.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult r) {
                    res[0] = r;
                    resL.countDown();
                }
            }, k.h);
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
                a.log(tag + "RAW " + rsz + " сохранён (в архив снимков прогона): " + name);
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

    // ------------------------------------------------------------------ 3.4 пара по очереди

    private void sequential() throws Exception {
        a.log("Телефон должен стоять неподвижно: два снимка с разных объективов — это стереопара с маленьким сдвигом.");
        long t0 = shoot("0");
        long t1 = shoot("2");
        if (t0 > 0 && t1 > 0) a.log("Между снимками прошло " + f1((t1 - t0) / 1e6) + " мс.");
    }

    /** Полноразмерный JPEG с камеры; возвращает метку времени кадра или 0. */
    private long shoot(String id) throws Exception {
        final String tag = "[" + id + "] ";
        final CameraCharacteristics cc = k.cm.getCameraCharacteristics(id);
        StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        if (map == null) return 0;
        Size js = CamKit.maxSize(map.getOutputSizes(ImageFormat.JPEG));
        CamKit.Dev dv = k.open(id, tag);
        if (dv == null) return 0;
        final CameraDevice dev = dv.d;
        final ImageReader prev = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 3);
        final ImageReader jpg = ImageReader.newInstance(js.getWidth(), js.getHeight(), ImageFormat.JPEG, 2);
        prev.setOnImageAvailableListener(rd -> {
            try {
                Image im = rd.acquireNextImage();
                if (im != null) im.close();
            } catch (Throwable ignored) {
            }
        }, k.h);
        final byte[][] bytes = new byte[1][];
        final CountDownLatch jl = new CountDownLatch(1);
        jpg.setOnImageAvailableListener(rd -> {
            Image im = null;
            try {
                im = rd.acquireNextImage();
                if (im == null) return;
                ByteBuffer bb = im.getPlanes()[0].getBuffer();
                byte[] arr = new byte[bb.remaining()];
                bb.get(arr);
                if (bytes[0] == null) {
                    bytes[0] = arr;
                    jl.countDown();
                }
            } catch (Throwable ignored) {
            } finally {
                if (im != null) im.close();
            }
        }, k.h);
        CameraCaptureSession ss = null;
        try {
            ss = k.session(dev, Arrays.asList(new OutputConfiguration(prev.getSurface()), new OutputConfiguration(jpg.getSurface())), tag);
            if (ss == null) return 0;
            CaptureRequest.Builder pb = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            pb.addTarget(prev.getSurface());
            CamKit.basic(pb);
            ss.setRepeatingRequest(pb.build(), null, k.h);
            Thread.sleep(1500);
            final TotalCaptureResult[] res = new TotalCaptureResult[1];
            CaptureRequest.Builder sb = dev.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            sb.addTarget(jpg.getSurface());
            CamKit.basic(sb);
            sb.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
            int[] ois = cc.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION);
            if (ois != null) for (int m : ois) if (m == 0) sb.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, 0);
            ss.capture(sb.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult r) {
                    res[0] = r;
                }
            }, k.h);
            if (!jl.await(6, TimeUnit.SECONDS)) {
                a.log(tag + "снимок не пришёл");
                return 0;
            }
            Thread.sleep(200);
            String name = "seq_cam" + id + "_" + MainActivity.stamp() + ".jpg";
            boolean ok = a.savePicture(name, "image/jpeg", bytes[0]);
            long ts = 0;
            if (res[0] != null) {
                Long t = res[0].get(CaptureResult.SENSOR_TIMESTAMP);
                ts = t == null ? 0 : t;
                a.log(tag + js + (ok ? " сохранён: " + name : " не сохранён") + "; фокус " + res[0].get(CaptureResult.LENS_FOCUS_DISTANCE)
                        + " дптр, выдержка " + res[0].get(CaptureResult.SENSOR_EXPOSURE_TIME) + " нс, ISO "
                        + res[0].get(CaptureResult.SENSOR_SENSITIVITY));
            }
            ss.stopRepeating();
            return ts;
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            dev.close();
            Thread.sleep(400);
            prev.close();
            jpg.close();
        }
    }
}
