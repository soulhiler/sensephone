package ra.scan3d.probe;

import android.graphics.ImageFormat;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.media.Image;
import android.media.ImageReader;
import android.os.Handler;
import android.os.SystemClock;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;

import static ra.scan3d.probe.CamKit.f1;

/**
 * Рискованный опыт: основная и широкоугольная одновременно через логическую камеру 4
 * (через неё штатное приложение отдаляет до 0.6x). В v0.2 похожий опыт на камере 5 подвесил драйвер,
 * поэтому здесь: маленькие кадры, проверка исправности до и после, остановка через 2 с без кадров.
 */
final class Probe4 {

    private final MainActivity a;
    private final CamKit k;

    Probe4(MainActivity a, Handler h) {
        this.a = a;
        this.k = new CamKit(a, h);
    }

    void run() throws InterruptedException {
        a.log("ВНИМАНИЕ: в v0.2 похожий опыт подвесил драйвер камеры до перезагрузки. Здесь он бережнее и сразу "
                + "останавливается, если кадров нет. Если в конце будет сообщение о сбое — перезагрузите телефон.");
        if (!k.healthy()) return;

        a.section("4.1 КАМЕРА 4: ОБЫЧНЫЙ ПОТОК + ПОТОК ШИРОКОУГОЛЬНОЙ (640x480)");
        boolean ok = false;
        try {
            ok = pair("4", null, "2");
        } catch (Throwable t) {
            a.log("исключение: " + t);
        }
        a.saveReport(false);
        if (!k.healthy()) return;

        if (!ok) {
            a.log("4.2 пропущен: первый вариант не дал кадров с обеих камер.");
            return;
        }
        a.section("4.2 КАМЕРА 4: ДВА ФИЗИЧЕСКИХ ПОТОКА 0 И 2 (640x480)");
        try {
            pair("4", "0", "2");
        } catch (Throwable t) {
            a.log("исключение: " + t);
        }
        a.saveReport(false);
        k.healthy();
    }

    /** physA == null — обычный (логический) поток; physB — физическая камера второго потока. */
    private boolean pair(String logicalId, final String physA, final String physB) throws Exception {
        final String tag = "[" + logicalId + "] ";
        final String nameA = physA == null ? "логический" : "физ. " + physA;
        final String nameB = "физ. " + physB;
        CamKit.Dev dv = k.open(logicalId, tag);
        if (dv == null) return false;
        final CameraDevice dev = dv.d;
        final ImageReader rA = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 4);
        final ImageReader rB = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 4);
        final List<Long> tA = Collections.synchronizedList(new ArrayList<>());
        final List<Long> tB = Collections.synchronizedList(new ArrayList<>());
        final AtomicBoolean grab = new AtomicBoolean(false);
        final byte[][] shot = new byte[2][];
        rA.setOnImageAvailableListener(r -> {
            Image im = null;
            try {
                im = r.acquireNextImage();
                if (im == null) return;
                tA.add(im.getTimestamp());
                if (grab.get() && shot[0] == null) shot[0] = CamKit.toJpeg(im);
            } catch (Throwable ignored) {
            } finally {
                if (im != null) im.close();
            }
        }, k.h);
        rB.setOnImageAvailableListener(r -> {
            Image im = null;
            try {
                im = r.acquireNextImage();
                if (im == null) return;
                tB.add(im.getTimestamp());
                if (grab.get() && shot[1] == null) shot[1] = CamKit.toJpeg(im);
            } catch (Throwable ignored) {
            } finally {
                if (im != null) im.close();
            }
        }, k.h);

        CameraCaptureSession ss = null;
        final List<Double> physGap = Collections.synchronizedList(new ArrayList<>());
        final TotalCaptureResult[] last = new TotalCaptureResult[1];
        final int[] failures = {0};
        try {
            OutputConfiguration oA = new OutputConfiguration(rA.getSurface());
            if (physA != null) oA.setPhysicalCameraId(physA);
            OutputConfiguration oB = new OutputConfiguration(rB.getSurface());
            oB.setPhysicalCameraId(physB);
            List<OutputConfiguration> outs = Arrays.asList(oA, oB);
            Boolean sup = null;
            try {
                sup = dev.isSessionConfigurationSupported(new SessionConfiguration(SessionConfiguration.SESSION_REGULAR, outs, k.ex,
                        new CameraCaptureSession.StateCallback() {
                            @Override
                            public void onConfigured(CameraCaptureSession s) {
                            }

                            @Override
                            public void onConfigureFailed(CameraCaptureSession s) {
                            }
                        }));
            } catch (Throwable t) {
                a.log(tag + "система не ответила, поддерживается ли такая сессия: " + t.getClass().getSimpleName());
            }
            if (sup != null) a.log(tag + "система заранее говорит, что сессия поддерживается: " + sup
                    + (sup ? " (в v0.2 тоже было «да» — и драйвер завис, так что это не гарантия)" : ""));
            if (Boolean.FALSE.equals(sup)) {
                a.log(tag + "раз система говорит «нет» — не пробую, чтобы не рисковать");
                return false;
            }
            ss = k.session(dev, outs, tag);
            if (ss == null) return false;
            CaptureRequest.Builder b = dev.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            b.addTarget(rA.getSurface());
            b.addTarget(rB.getSurface());
            CamKit.basic(b);
            ss.setRepeatingRequest(b.build(), new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureCompleted(CameraCaptureSession cs, CaptureRequest rq, TotalCaptureResult res) {
                    try {
                        last[0] = res;
                        Map<String, ? extends CaptureResult> pr = CamKit.phys(res);
                        Long ta = null, tb = null;
                        if (physA == null) ta = res.get(CaptureResult.SENSOR_TIMESTAMP);
                        else if (pr != null && pr.containsKey(physA)) ta = pr.get(physA).get(CaptureResult.SENSOR_TIMESTAMP);
                        if (pr != null && pr.containsKey(physB)) tb = pr.get(physB).get(CaptureResult.SENSOR_TIMESTAMP);
                        if (ta != null && tb != null) physGap.add((ta - tb) / 1e6);
                    } catch (Throwable ignored) {
                    }
                }

                @Override
                public void onCaptureFailed(CameraCaptureSession cs, CaptureRequest rq, android.hardware.camera2.CaptureFailure f) {
                    failures[0]++;
                }
            }, k.h);

            // сторож: 2 с ждём первые кадры; если их нет — сразу останавливаемся
            long t0 = SystemClock.elapsedRealtime();
            while (SystemClock.elapsedRealtime() - t0 < 2000 && (tA.isEmpty() || tB.isEmpty())) Thread.sleep(100);
            if (tA.isEmpty() && tB.isEmpty()) {
                a.log(tag + "за 2 с нет ни одного кадра — останавливаю опыт, чтобы не подвесить драйвер");
            } else {
                Thread.sleep(1000);
                grab.set(true);
                Thread.sleep(1500);
            }
            try {
                ss.stopRepeating();
            } catch (Throwable t) {
                a.log(tag + "остановка потока: " + t.getClass().getSimpleName());
            }
            Thread.sleep(300);

            List<Long> cA, cB;
            synchronized (tA) {
                cA = new ArrayList<>(tA);
            }
            synchronized (tB) {
                cB = new ArrayList<>(tB);
            }
            a.log(tag + "кадров: " + nameA + " — " + cA.size() + " (" + f1(CamKit.fps(cA)) + " к/с), " + nameB + " — "
                    + cB.size() + " (" + f1(CamKit.fps(cB)) + " к/с), сбоев кадра " + failures[0]);
            if (!cA.isEmpty() && !cB.isEmpty()) {
                List<Double> g = CamKit.pairGaps(cA, cB);
                a.log(tag + "РАСХОЖДЕНИЕ кадров пары по меткам изображений: медиана " + f1(CamKit.median(g)) + " мс, максимум "
                        + f1(CamKit.maxAbs(g)) + " мс");
            }
            List<Double> pg;
            synchronized (physGap) {
                pg = new ArrayList<>(physGap);
            }
            if (!pg.isEmpty()) {
                a.log(tag + "РАСХОЖДЕНИЕ по меткам камер в одном запросе: медиана " + f1(CamKit.median(pg)) + " мс, максимум "
                        + f1(CamKit.maxAbs(pg)) + " мс, запросов " + pg.size());
            }
            TotalCaptureResult lr = last[0];
            if (lr != null) {
                a.log(tag + "активная физическая камера обычного потока: " + lr.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID)
                        + ", зум " + lr.get(CaptureResult.CONTROL_ZOOM_RATIO));
                Map<String, ? extends CaptureResult> pr = CamKit.phys(lr);
                if (pr != null) {
                    for (Map.Entry<String, ? extends CaptureResult> e : pr.entrySet()) {
                        CaptureResult r = e.getValue();
                        a.log(tag + "физ. " + e.getKey() + ": фокусное " + r.get(CaptureResult.LENS_FOCAL_LENGTH)
                                + ", калибровка " + MainActivity.fmt(r.get(CaptureResult.LENS_INTRINSIC_CALIBRATION))
                                + ", дисторсия " + MainActivity.fmt(r.get(CaptureResult.LENS_DISTORTION))
                                + ", положение " + MainActivity.fmt(r.get(CaptureResult.LENS_POSE_TRANSLATION))
                                + ", поворот " + MainActivity.fmt(r.get(CaptureResult.LENS_POSE_ROTATION)));
                    }
                }
                k.dumpVendorResult(tag, lr);
            }
            String[] names = {physA == null ? "logical" : "cam" + physA, "cam" + physB};
            for (int i = 0; i < 2; i++) {
                if (shot[i] != null) {
                    String n = "pair" + logicalId + "_" + names[i] + "_" + MainActivity.stamp() + ".jpg";
                    a.log(tag + "кадр пары " + (a.savePicture(n, "image/jpeg", shot[i]) ? "сохранён: " + n : "не сохранён"));
                }
            }
            return !cA.isEmpty() && !cB.isEmpty();
        } finally {
            try {
                if (ss != null) ss.close();
            } catch (Throwable ignored) {
            }
            dev.close();
            Thread.sleep(500);
            rA.close();
            rB.close();
        }
    }
}
