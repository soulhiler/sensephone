package ra.scan3d.probe;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.SystemClock;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;

import java.io.BufferedReader;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Окно с облаком точек (x y z r g b). Палец — вращать, два пальца — приблизить.
 * Зелёные точки (0,255,0) — положения камеры, рисуются крупнее.
 * Если долго не трогать и включено автовращение — облако медленно поворачивается.
 */
final class CloudView extends GLSurfaceView {

    /** Облако после центрирования и масштабирования. */
    static final class Cloud {
        float[] data;
        int n, cams;
    }

    private volatile float yaw = 0, pitch = 15, dist = 3f;
    private volatile long lastTouch;
    private final boolean autoRotate;
    private final ScaleGestureDetector pinch;
    private float lx, ly;
    private final R3D renderer = new R3D();

    CloudView(Context ctx, boolean autoRotate) {
        super(ctx);
        this.autoRotate = autoRotate;
        setEGLContextClientVersion(2);
        setRenderer(renderer);
        setRenderMode(RENDERMODE_CONTINUOUSLY);
        pinch = new ScaleGestureDetector(ctx, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override
            public boolean onScale(ScaleGestureDetector g) {
                dist = Math.max(0.3f, Math.min(20f, dist / g.getScaleFactor()));
                return true;
            }
        });
    }

    void setCloud(Cloud c) {
        queueEvent(() -> renderer.upload(c));
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        lastTouch = SystemClock.uptimeMillis();
        pinch.onTouchEvent(e);
        if (e.getPointerCount() == 1) {
            if (e.getAction() == MotionEvent.ACTION_MOVE) {
                yaw += (e.getX() - lx) * 0.3f;
                pitch = Math.max(-89, Math.min(89, pitch + (e.getY() - ly) * 0.3f));
            }
            lx = e.getX();
            ly = e.getY();
        }
        return true;
    }

    /** Чтение ASCII PLY из OpenMVG; центр — медиана, масштаб — по 90% ближайших к центру точек. */
    static Cloud loadPly(String path) throws Exception {
        int nv = 0;
        float[] raw;
        try (BufferedReader br = new BufferedReader(new InputStreamReader(new FileInputStream(path), StandardCharsets.US_ASCII), 1 << 16)) {
            String line;
            while ((line = br.readLine()) != null) {
                if (line.startsWith("element vertex")) nv = Integer.parseInt(line.substring(15).trim());
                if (line.startsWith("end_header")) break;
            }
            raw = new float[nv * 6];
            int i = 0;
            while ((line = br.readLine()) != null && i < nv) {
                String[] f = line.trim().split("\\s+");
                if (f.length < 6) continue;
                for (int k = 0; k < 3; k++) raw[i * 6 + k] = Float.parseFloat(f[k]);
                for (int k = 3; k < 6; k++) raw[i * 6 + k] = Integer.parseInt(f[k]) / 255f;
                i++;
            }
            nv = i;
        }
        Cloud c = new Cloud();
        c.n = nv;
        c.data = raw;
        if (nv == 0) return c;
        float[] center = new float[3];
        float[] tmp = new float[nv];
        for (int k = 0; k < 3; k++) {
            for (int i = 0; i < nv; i++) tmp[i] = raw[i * 6 + k];
            Arrays.sort(tmp);
            center[k] = tmp[nv / 2];
        }
        float[] d = new float[nv];
        for (int i = 0; i < nv; i++) {
            float dx = raw[i * 6] - center[0], dy = raw[i * 6 + 1] - center[1], dz = raw[i * 6 + 2] - center[2];
            d[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (raw[i * 6 + 3] < 0.1f && raw[i * 6 + 4] > 0.9f && raw[i * 6 + 5] < 0.1f) c.cams++;
        }
        Arrays.sort(d);
        float scale = d[(int) (nv * 0.9f)] > 0 ? d[(int) (nv * 0.9f)] : 1f;
        for (int i = 0; i < nv; i++) {
            for (int k = 0; k < 3; k++) raw[i * 6 + k] = (raw[i * 6 + k] - center[k]) / scale;
        }
        return c;
    }

    private final class R3D implements GLSurfaceView.Renderer {
        private FloatBuffer buf;
        private int count;
        private int prog, aPos, aCol, uMvp;
        private final float[] proj = new float[16], view = new float[16], mvp = new float[16], model = new float[16], vm = new float[16];

        void upload(Cloud c) {
            if (c == null || c.n == 0) {
                count = 0;
                return;
            }
            FloatBuffer b = ByteBuffer.allocateDirect(c.n * 6 * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
            b.put(c.data, 0, c.n * 6).position(0);
            buf = b;
            count = c.n;
        }

        @Override
        public void onSurfaceCreated(GL10 gl, EGLConfig cfg) {
            GLES20.glClearColor(0.22f, 0.22f, 0.25f, 1f);
            GLES20.glEnable(GLES20.GL_DEPTH_TEST);
            String vs = "uniform mat4 uMvp; attribute vec3 aPos; attribute vec3 aCol; varying vec3 vCol;"
                    + "void main(){ vCol=aCol; gl_Position=uMvp*vec4(aPos,1.0);"
                    + " gl_PointSize = (aCol.r < 0.1 && aCol.g > 0.9 && aCol.b < 0.1) ? 16.0 : 7.0; }";
            String fs = "precision mediump float; varying vec3 vCol; void main(){ gl_FragColor=vec4(sqrt(vCol),1.0); }";
            prog = GLES20.glCreateProgram();
            GLES20.glAttachShader(prog, shader(GLES20.GL_VERTEX_SHADER, vs));
            GLES20.glAttachShader(prog, shader(GLES20.GL_FRAGMENT_SHADER, fs));
            GLES20.glLinkProgram(prog);
            aPos = GLES20.glGetAttribLocation(prog, "aPos");
            aCol = GLES20.glGetAttribLocation(prog, "aCol");
            uMvp = GLES20.glGetUniformLocation(prog, "uMvp");
        }

        private int shader(int type, String src) {
            int s = GLES20.glCreateShader(type);
            GLES20.glShaderSource(s, src);
            GLES20.glCompileShader(s);
            return s;
        }

        @Override
        public void onSurfaceChanged(GL10 gl, int w, int h) {
            GLES20.glViewport(0, 0, w, h);
            Matrix.perspectiveM(proj, 0, 50f, (float) w / Math.max(1, h), 0.01f, 100f);
        }

        @Override
        public void onDrawFrame(GL10 gl) {
            if (autoRotate && SystemClock.uptimeMillis() - lastTouch > 3000) yaw += 0.4f;
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
            if (count == 0 || buf == null) return;
            Matrix.setLookAtM(view, 0, 0, 0, dist, 0, 0, 0, 0, 1, 0);
            Matrix.setIdentityM(model, 0);
            Matrix.rotateM(model, 0, pitch, 1, 0, 0);
            Matrix.rotateM(model, 0, yaw, 0, 1, 0);
            Matrix.rotateM(model, 0, 180, 1, 0, 0); // у OpenMVG ось Y смотрит вниз
            Matrix.multiplyMM(vm, 0, view, 0, model, 0);
            Matrix.multiplyMM(mvp, 0, proj, 0, vm, 0);
            GLES20.glUseProgram(prog);
            GLES20.glUniformMatrix4fv(uMvp, 1, false, mvp, 0);
            buf.position(0);
            GLES20.glVertexAttribPointer(aPos, 3, GLES20.GL_FLOAT, false, 24, buf);
            GLES20.glEnableVertexAttribArray(aPos);
            buf.position(3);
            GLES20.glVertexAttribPointer(aCol, 3, GLES20.GL_FLOAT, false, 24, buf);
            GLES20.glEnableVertexAttribArray(aCol);
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
        }
    }
}
