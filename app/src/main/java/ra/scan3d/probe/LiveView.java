package ra.scan3d.probe;

import android.content.Context;
import android.opengl.GLES30;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.SystemClock;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.IntBuffer;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Окно живой модели. Два вида:
 * «с камеры» — модель показана с того же места, откуда сейчас смотрит телефон (видно, что уже покрыто);
 * «облёт» — модель вокруг своего центра: палец — вращать, два пальца — ближе/дальше.
 * Касание переключает вид. Голубой куб — область, в которой строится модель.
 */
final class LiveView extends GLSurfaceView {

    interface PoseSource {
        boolean pose(double[] out12);
    }

    private volatile boolean follow = true;
    private volatile boolean studied = false; // показ «изученности» вместо цвета
    private volatile boolean showBox = true;  // голубой куб области модели
    private volatile float yaw = 0, pitch = 25, distMul = 1.6f;
    private volatile long lastTouch;
    private volatile double fx = 464.6;
    private volatile int imgW = 640, imgH = 480, orient = 90;
    private volatile double[] vol;
    private volatile PoseSource src;
    private volatile boolean everPose;
    private final ScaleGestureDetector pinch;
    private final GestureDetector gest;
    private final Rend rend = new Rend();
    private Runnable onModeChange;

    LiveView(Context ctx) {
        super(ctx);
        setEGLContextClientVersion(3);
        setPreserveEGLContextOnPause(true);
        setRenderer(rend);
        setRenderMode(RENDERMODE_CONTINUOUSLY);
        pinch = new ScaleGestureDetector(ctx, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override
            public boolean onScale(ScaleGestureDetector g) {
                distMul = Math.max(0.5f, Math.min(6f, distMul / g.getScaleFactor()));
                follow = false;
                return true;
            }
        });
        gest = new GestureDetector(ctx, new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onSingleTapUp(MotionEvent e) {
                follow = !follow;
                if (onModeChange != null) onModeChange.run();
                return true;
            }

            @Override
            public boolean onScroll(MotionEvent a, MotionEvent b, float dx, float dy) {
                if (b.getPointerCount() > 1) return false;
                if (follow) {
                    follow = false;
                    if (onModeChange != null) onModeChange.run();
                }
                yaw -= dx * 0.3f;
                pitch = Math.max(-80, Math.min(80, pitch - dy * 0.3f));
                return true;
            }
        });
    }

    void setOnModeChange(Runnable r) {
        onModeChange = r;
    }

    void setCamera(double fx, int w, int h, int orientation) {
        this.fx = fx;
        imgW = w;
        imgH = h;
        orient = ((orientation % 360) + 360) % 360;
    }

    void setSource(PoseSource s) {
        src = s;
        everPose = false;
    }

    void setVolume(double[] v) {
        vol = v;
    }

    void setFollow(boolean f) {
        follow = f;
    }

    boolean isFollow() {
        return follow;
    }

    /** Раскрасить модель по изученности: красное — смотрели мало, жёлтое — средне, зелёное — достаточно. */
    void setStudied(boolean s) {
        studied = s;
    }

    void setShowBox(boolean b) {
        showBox = b;
    }

    void setMesh(float[] v, int[] f) {
        queueEvent(() -> rend.upload(v, f));
    }

    void clear() {
        vol = null;
        queueEvent(() -> rend.upload(null, null));
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        lastTouch = SystemClock.uptimeMillis();
        pinch.onTouchEvent(e);
        gest.onTouchEvent(e);
        return true;
    }

    private final class Rend implements GLSurfaceView.Renderer {
        private int prog, uMvp, uView, uFlat, uStudy;
        private final int[] bufs = new int[3];
        private int nIdx, nBox;
        private final float[] proj = new float[16], view = new float[16], mvp = new float[16];
        private final double[] pose = new double[12];
        private int vw = 1, vh = 1;
        private double[] boxFor;

        private float[] lastV;   // последняя сетка — заново в буферы, если окно пересоздалось
        private int[] lastF;

        void upload(float[] v, int[] f) {
            lastV = v;
            lastF = f;
            if (bufs[0] == 0) return;   // окно ещё не готово — загрузится в onSurfaceCreated
            if (v == null || f == null || f.length == 0) {
                nIdx = 0;
                return;
            }
            FloatBuffer fb = ByteBuffer.allocateDirect(v.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
            fb.put(v).position(0);
            IntBuffer ib = ByteBuffer.allocateDirect(f.length * 4).order(ByteOrder.nativeOrder()).asIntBuffer();
            ib.put(f).position(0);
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, bufs[0]);
            GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, v.length * 4, fb, GLES30.GL_DYNAMIC_DRAW);
            GLES30.glBindBuffer(GLES30.GL_ELEMENT_ARRAY_BUFFER, bufs[1]);
            GLES30.glBufferData(GLES30.GL_ELEMENT_ARRAY_BUFFER, f.length * 4, ib, GLES30.GL_DYNAMIC_DRAW);
            nIdx = f.length;
        }

        private void uploadBox(double[] v) {
            double c0 = v[0], c1 = v[1], c2 = v[2], s = v[3] / 2;
            float[] d = new float[24 * 10];
            int k = 0;
            for (int e = 0; e < 12; e++) {
                int axis = e / 4, a = e % 4;
                for (int end = 0; end < 2; end++) {
                    double[] p = new double[3];
                    int b1 = (axis + 1) % 3, b2 = (axis + 2) % 3;
                    p[axis] = end == 0 ? -s : s;
                    p[b1] = (a & 1) != 0 ? s : -s;
                    p[b2] = (a & 2) != 0 ? s : -s;
                    d[k++] = (float) (c0 + p[0]);
                    d[k++] = (float) (c1 + p[1]);
                    d[k++] = (float) (c2 + p[2]);
                    d[k++] = 0; d[k++] = 0; d[k++] = 1;
                    d[k++] = 0.35f; d[k++] = 0.8f; d[k++] = 1f;
                    d[k++] = 100f;
                }
            }
            FloatBuffer fb = ByteBuffer.allocateDirect(d.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
            fb.put(d).position(0);
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, bufs[2]);
            GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, d.length * 4, fb, GLES30.GL_STATIC_DRAW);
            nBox = 24;
            boxFor = v;
        }

        @Override
        public void onSurfaceCreated(GL10 gl, EGLConfig cfg) {
            GLES30.glClearColor(0.16f, 0.17f, 0.2f, 1f);
            String vs = "#version 300 es\n"
                    + "uniform mat4 uMvp; uniform mat4 uView;\n"
                    + "layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm; layout(location=2) in vec3 aCol;\n"
                    + "layout(location=3) in float aW; uniform float uStudy;\n"
                    + "out vec3 vCol; out vec3 vN;\n"
                    + "void main(){ float k=clamp(aW/6.0,0.0,1.0);\n"
                    + " vec3 st= k<0.5 ? mix(vec3(0.9,0.15,0.1),vec3(0.95,0.85,0.1),k*2.0) : mix(vec3(0.95,0.85,0.1),vec3(0.15,0.8,0.25),k*2.0-1.0);\n"
                    + " vCol= uStudy>0.5 ? st*st : aCol; vN=mat3(uView)*aNrm; gl_Position=uMvp*vec4(aPos,1.0); }\n";
            String fs = "#version 300 es\nprecision mediump float;\n"
                    + "in vec3 vCol; in vec3 vN; uniform float uFlat; out vec4 o;\n"
                    + "void main(){ vec3 n=normalize(vN); float l=0.32+0.68*abs(n.z);\n"
                    + " vec3 c=uFlat>0.5? vCol : sqrt(vCol)*l; o=vec4(c,1.0); }\n";
            prog = GLES30.glCreateProgram();
            GLES30.glAttachShader(prog, shader(GLES30.GL_VERTEX_SHADER, vs));
            GLES30.glAttachShader(prog, shader(GLES30.GL_FRAGMENT_SHADER, fs));
            GLES30.glLinkProgram(prog);
            uMvp = GLES30.glGetUniformLocation(prog, "uMvp");
            uView = GLES30.glGetUniformLocation(prog, "uView");
            uFlat = GLES30.glGetUniformLocation(prog, "uFlat");
            uStudy = GLES30.glGetUniformLocation(prog, "uStudy");
            GLES30.glGenBuffers(3, bufs, 0);
            nIdx = 0;
            nBox = 0;
            boxFor = null;
            if (lastV != null) upload(lastV, lastF);
        }

        private int shader(int type, String s) {
            int sh = GLES30.glCreateShader(type);
            GLES30.glShaderSource(sh, s);
            GLES30.glCompileShader(sh);
            return sh;
        }

        @Override
        public void onSurfaceChanged(GL10 gl, int w, int h) {
            GLES30.glViewport(0, 0, w, h);
            vw = Math.max(1, w);
            vh = Math.max(1, h);
        }

        // вершина: место, нормаль, цвет, изученность — 10 чисел
        private void attribs(int buf) {
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buf);
            GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 40, 0);
            GLES30.glVertexAttribPointer(1, 3, GLES30.GL_FLOAT, false, 40, 12);
            GLES30.glVertexAttribPointer(2, 3, GLES30.GL_FLOAT, false, 40, 24);
            GLES30.glVertexAttribPointer(3, 1, GLES30.GL_FLOAT, false, 40, 36);
            for (int a = 0; a < 4; a++) GLES30.glEnableVertexAttribArray(a);
        }

        @Override
        public void onDrawFrame(GL10 gl) {
            GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT | GLES30.GL_DEPTH_BUFFER_BIT);
            double[] v = vol;
            if (v == null) return;
            if (boxFor != v) uploadBox(v);
            PoseSource ps = src;
            boolean have = false;
            if (ps != null && ps.pose(pose)) {
                have = true;
                everPose = true;
            }
            float aspect = (float) vw / vh;
            if (follow && (have || everPose)) {
                // вид из камеры: оси экрана получаются из осей камеры поворотом на угол установки матрицы
                double[] M;
                switch (orient) {
                    case 90: M = new double[]{0, -1, 0, -1, 0, 0, 0, 0, -1}; break;
                    case 180: M = new double[]{-1, 0, 0, 0, 1, 0, 0, 0, -1}; break;
                    case 270: M = new double[]{0, 1, 0, 1, 0, 0, 0, 0, -1}; break;
                    default: M = new double[]{1, 0, 0, 0, -1, 0, 0, 0, -1};
                }
                Matrix.setIdentityM(view, 0);
                for (int r = 0; r < 3; r++) {
                    double t = 0;
                    for (int c = 0; c < 3; c++) {
                        double s = 0;
                        for (int k = 0; k < 3; k++) s += M[r * 3 + k] * pose[k * 3 + c];
                        view[c * 4 + r] = (float) s;
                        t += M[r * 3 + c] * pose[9 + c];
                    }
                    view[12 + r] = (float) t;
                }
                double half = (orient == 90 || orient == 270) ? imgW / 2.0 : imgH / 2.0;
                float fovy = (float) Math.toDegrees(2 * Math.atan(half / fx));
                Matrix.perspectiveM(proj, 0, fovy, aspect, 0.02f, 30f);
            } else {
                if (SystemClock.uptimeMillis() - lastTouch > 4000 && !follow) yaw += 0.3f;
                double[] up = {v[4], v[5], v[6]};
                double un = Math.sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
                if (un < 0.5) { up = new double[]{0, -1, 0}; un = 1; }
                for (int i = 0; i < 3; i++) up[i] /= un;
                double[] f = {0, 0, -1}; // от центра к первому положению камеры
                double d = f[0] * up[0] + f[1] * up[1] + f[2] * up[2];
                for (int i = 0; i < 3; i++) f[i] -= d * up[i];
                double fn = Math.sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
                if (fn < 1e-3) { f = new double[]{1, 0, 0}; fn = 1; }
                for (int i = 0; i < 3; i++) f[i] /= fn;
                double[] s = {up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2], up[0] * f[1] - up[1] * f[0]};
                double ya = Math.toRadians(yaw), pi = Math.toRadians(pitch);
                double dist = v[3] * distMul;
                float[] eye = new float[3];
                for (int i = 0; i < 3; i++)
                    eye[i] = (float) (v[i] + dist * (Math.cos(pi) * (Math.cos(ya) * f[i] + Math.sin(ya) * s[i]) + Math.sin(pi) * up[i]));
                Matrix.setLookAtM(view, 0, eye[0], eye[1], eye[2], (float) v[0], (float) v[1], (float) v[2],
                        (float) up[0], (float) up[1], (float) up[2]);
                Matrix.perspectiveM(proj, 0, 50f, aspect, 0.01f, 50f);
            }
            Matrix.multiplyMM(mvp, 0, proj, 0, view, 0);
            GLES30.glUseProgram(prog);
            GLES30.glUniformMatrix4fv(uMvp, 1, false, mvp, 0);
            GLES30.glUniformMatrix4fv(uView, 1, false, view, 0);
            GLES30.glEnable(GLES30.GL_DEPTH_TEST);
            GLES30.glDisable(GLES30.GL_CULL_FACE);
            if (nIdx > 0) {
                GLES30.glUniform1f(uFlat, 0f);
                GLES30.glUniform1f(uStudy, studied ? 1f : 0f);
                attribs(bufs[0]);
                GLES30.glBindBuffer(GLES30.GL_ELEMENT_ARRAY_BUFFER, bufs[1]);
                GLES30.glDrawElements(GLES30.GL_TRIANGLES, nIdx, GLES30.GL_UNSIGNED_INT, 0);
            }
            if (showBox && nBox > 0) {
                GLES30.glUniform1f(uFlat, 1f);
                GLES30.glUniform1f(uStudy, 0f);
                attribs(bufs[2]);
                GLES30.glDrawArrays(GLES30.GL_LINES, 0, nBox);
            }
        }
    }
}
