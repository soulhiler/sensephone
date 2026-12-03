package ra.scan3d.probe;

import android.media.Image;

import java.util.concurrent.locks.ReentrantReadWriteLock;

/**
 * Своя живая модель (библиотека scan3dlive): по видео 640×480 и гироскопу следит за положением телефона,
 * по ключевым кадрам считает глубину и сшивает её в объёмную модель, из которой каждую секунду
 * получается сетка. Все вызовы безопасны из разных потоков; после release() — ничего не делают.
 */
final class LiveFusion {
    static final boolean available;
    static final String loadError;

    static {
        boolean ok = false;
        String err = null;
        try {
            System.loadLibrary("scan3dlive");
            ok = true;
        } catch (Throwable t) {
            err = t.toString();
        }
        available = ok;
        loadError = err;
    }

    static final int ST_STATE = 0, ST_FPS = 1, ST_TRACKS = 2, ST_MAPTRACKS = 3, ST_MAPPOINTS = 4, ST_KFS = 5, ST_DEPTHS = 6,
            ST_VERTS = 7, ST_TRIS = 8, ST_MS_TRACK = 9, ST_MS_DEPTH = 10, ST_MS_FUSE = 11, ST_MS_MESH = 12, ST_MESHVER = 13,
            ST_FOCUS = 14, ST_VOLSIDE = 15, ST_AXIS = 16, ST_DROPPED = 17, ST_FRAMES = 18, ST_LOST = 19, ST_INITPAR = 20,
            ST_ANCHORS = 21, ST_ANCHOR_FIX = 22;

    private final ReentrantReadWriteLock lock = new ReentrantReadWriteLock();
    private long h;
    final int width, height, orientation;
    final double fx, fy, cx, cy;
    final String dir;

    /** anchors — будут снимки-якоря: модель хранит свои карты глубины, чтобы по снимкам поправить и вплавить их заново. */
    LiveFusion(int w, int hh, double fx, double fy, double cx, double cy, double focusM, double expNs, int orientation,
               String dir, boolean anchors) {
        this.width = w;
        this.height = hh;
        this.fx = fx;
        this.fy = fy;
        this.cx = cx;
        this.cy = cy;
        this.orientation = orientation;
        this.dir = dir;
        int threads = Math.max(2, Math.min(4, Runtime.getRuntime().availableProcessors() / 2));
        h = nCreate(w, hh, fx, fy, cx, cy, focusM, expNs, orientation, dir, 128, threads, anchors);
    }

    void gyro(long t, float x, float y, float z) {
        lock.readLock().lock();
        try {
            if (h != 0) nGyro(h, t, x, y, z);
        } finally {
            lock.readLock().unlock();
        }
    }

    void setUp(double x, double y, double z) {
        lock.readLock().lock();
        try {
            if (h != 0) nSetUp(h, x, y, z);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** Кадр YUV_420_888; t — середина выдержки по часам гироскопа. Кадр копируется сразу, Image можно закрыть. */
    boolean frame(Image im, long t) {
        Image.Plane[] p = im.getPlanes();
        if (p.length < 3) return false;
        lock.readLock().lock();
        try {
            if (h == 0) return false;
            return nFrame(h, t, p[0].getBuffer(), p[0].getRowStride(), p[1].getBuffer(), p[2].getBuffer(),
                    p[1].getRowStride(), p[1].getPixelStride());
        } finally {
            lock.readLock().unlock();
        }
    }

    double[] status() {
        lock.readLock().lock();
        try {
            return h == 0 ? null : nStatus(h);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** Сделан снимок-якорь номер id; t — середина его выдержки по тем же часам, что кадры. */
    void anchorPhoto(int id, long t) {
        lock.readLock().lock();
        try {
            if (h != 0) nAnchorPhoto(h, id, t);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** Положения снимков по их общему расчёту: на номер — 9 чисел поворота (мир → камера) и 3 числа центра камеры. */
    void setAnchors(int[] ids, double[] r9, double[] c3) {
        lock.readLock().lock();
        try {
            if (h != 0) nSetAnchors(h, ids, r9, c3);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** out: 9 чисел поворота (мир → камера) и 3 сдвига. false — положение сейчас неизвестно. */
    boolean pose(double[] out) {
        lock.readLock().lock();
        try {
            return h != 0 && nPose(h, out);
        } finally {
            lock.readLock().unlock();
        }
    }

    float[] tracks() {
        lock.readLock().lock();
        try {
            return h == 0 ? null : nTracks(h);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** Если сетка новее known — кладёт в out[0] вершины, в out[1] треугольники и возвращает новую версию. */
    int mesh(int known, Object[] out) {
        lock.readLock().lock();
        try {
            return h == 0 ? known : nMesh(h, known, out);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** центр объёма xyz, сторона, «вверх» xyz — в системе первого кадра */
    double[] volume() {
        lock.readLock().lock();
        try {
            return h == 0 ? null : nVolume(h);
        } finally {
            lock.readLock().unlock();
        }
    }

    /** Дождаться построения последних кадров и записать модель в dir. Может занять секунду-две. */
    String finish() {
        lock.readLock().lock();
        try {
            return h == 0 ? "" : nFinish(h);
        } finally {
            lock.readLock().unlock();
        }
    }

    void release() {
        lock.writeLock().lock();
        try {
            if (h != 0) nDestroy(h);
            h = 0;
        } finally {
            lock.writeLock().unlock();
        }
    }

    /** Ход уточнения: сколько кадров из скольких уже пересчитано. */
    interface RefineProgress {
        void step(int done, int total);
    }

    /**
     * Уточнение модели после съёмки (см. lf_refine.h): положения ключевых кадров — по самим кадрам (poses — по строке
     * «id, R 9 чисел, центр 3 числа»), глубина каждого кадра и модель — заново. Модель — в outPly, если получилась;
     * возвращает отчёт. Минута-две; вызывать не из потока экрана.
     */
    static String refine(String kfDir, String log, String poses, String outPly, int threads, double[] up, RefineProgress p) {
        if (!available) return "уточнение: нет библиотеки (" + loadError + ")";
        return nRefine(kfDir, log, poses, outPly, threads, up, p);
    }

    /** Прервать идущее уточнение: оно вернётся на следующем кадре и модель не запишет. */
    static void cancelRefine() {
        if (available) nRefineCancel();
    }

    private static native String nRefine(String kfDir, String log, String poses, String out, int threads, double[] up,
                                         RefineProgress p);
    private static native void nRefineCancel();
    private static native long nCreate(int w, int h, double fx, double fy, double cx, double cy, double focusM,
                                       double expNs, int orient, String dir, int volN, int threads, boolean anchors);
    private static native void nAnchorPhoto(long h, int id, long t);
    private static native void nSetAnchors(long h, int[] ids, double[] r9, double[] c3);
    private static native void nGyro(long h, long t, float x, float y, float z);
    private static native void nSetUp(long h, double x, double y, double z);
    private static native boolean nFrame(long h, long t, java.nio.ByteBuffer y, int ys, java.nio.ByteBuffer u,
                                         java.nio.ByteBuffer v, int uvs, int uvps);
    private static native double[] nStatus(long h);
    private static native boolean nPose(long h, double[] out);
    private static native float[] nTracks(long h);
    private static native int nMesh(long h, int known, Object[] out);
    private static native double[] nVolume(long h);
    private static native String nFinish(long h);
    private static native void nDestroy(long h);
}
