package ra.scan3d.probe;

import android.app.Activity;
import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Bundle;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.widget.FrameLayout;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Locale;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/** Просмотр облака точек (PLY из OpenMVG): вращение одним пальцем, приближение двумя. */
public class PointCloudActivity extends Activity {

    static final String EXTRA_PLY = "ply";

    private float yaw = 0, pitch = 0, dist = 3f;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        String path = getIntent().getStringExtra(EXTRA_PLY);
        float[] data;
        int n;
        String info;
        try {
            Object[] r = load(path);
            data = (float[]) r[0];
            n = (Integer) r[1];
            info = (String) r[2];
        } catch (Throwable t) {
            TextView tv = new TextView(this);
            tv.setText("Не смог открыть облако точек: " + t);
            setContentView(tv);
            return;
        }
        final float[] pts = data;
        final int count = n;
        FrameLayout root = new FrameLayout(this);
        View3D v = new View3D(this, pts, count);
        root.addView(v);
        TextView label = new TextView(this);
        label.setText(info + "\nЗелёные точки — где стояла камера. Палец — вращать, два пальца — приблизить.");
        label.setTextColor(0xffffffff);
        label.setShadowLayer(3, 0, 0, 0xff000000);
        label.setPadding(24, 120, 24, 24);
        root.addView(label);
        setContentView(root);
    }

    /** Чтение ASCII PLY: x y z r g b. Центрирование и масштаб по 90% ближайших к центру точек. */
    private static Object[] load(String path) throws Exception {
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
        // центр — медиана по каждой оси (устойчиво к выбросам)
        float[] c = new float[3];
        float[] tmp = new float[nv];
        for (int k = 0; k < 3; k++) {
            for (int i = 0; i < nv; i++) tmp[i] = raw[i * 6 + k];
            Arrays.sort(tmp);
            c[k] = nv > 0 ? tmp[nv / 2] : 0;
        }
        float[] d = new float[nv];
        for (int i = 0; i < nv; i++) {
            float dx = raw[i * 6] - c[0], dy = raw[i * 6 + 1] - c[1], dz = raw[i * 6 + 2] - c[2];
            d[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
        }
        float[] ds = d.clone();
        Arrays.sort(ds);
        float scale = nv > 0 && ds[(int) (nv * 0.9f)] > 0 ? ds[(int) (nv * 0.9f)] : 1f;
        for (int i = 0; i < nv; i++) {
            for (int k = 0; k < 3; k++) raw[i * 6 + k] = (raw[i * 6 + k] - c[k]) / scale;
        }
        String info = String.format(Locale.US, "Точек: %d", nv);
        return new Object[]{raw, nv, info};
    }

    private final class View3D extends GLSurfaceView {
        private final ScaleGestureDetector pinch;
        private float lx, ly;

        View3D(Context ctx, float[] pts, int count) {
            super(ctx);
            setEGLContextClientVersion(2);
            setRenderer(new R3D(pts, count));
            setRenderMode(RENDERMODE_CONTINUOUSLY);
            pinch = new ScaleGestureDetector(ctx, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                @Override
                public boolean onScale(ScaleGestureDetector g) {
                    dist = Math.max(0.3f, Math.min(20f, dist / g.getScaleFactor()));
                    return true;
                }
            });
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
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
    }

    private final class R3D implements GLSurfaceView.Renderer {
        private final FloatBuffer buf;
        private final int count;
        private int prog, aPos, aCol, uMvp;
        private final float[] proj = new float[16], view = new float[16], mvp = new float[16], model = new float[16];

        R3D(float[] pts, int count) {
            this.count = count;
            buf = ByteBuffer.allocateDirect(pts.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
            buf.put(pts).position(0);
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
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
            Matrix.setLookAtM(view, 0, 0, 0, dist, 0, 0, 0, 0, 1, 0);
            Matrix.setIdentityM(model, 0);
            Matrix.rotateM(model, 0, pitch, 1, 0, 0);
            Matrix.rotateM(model, 0, yaw, 0, 1, 0);
            Matrix.rotateM(model, 0, 180, 1, 0, 0); // у OpenMVG ось Y смотрит вниз
            float[] vm = new float[16];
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
