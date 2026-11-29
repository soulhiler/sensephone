package ra.scan3d.probe;

import android.app.Activity;
import android.os.Bundle;
import android.widget.FrameLayout;
import android.widget.TextView;

/** Просмотр облака точек (PLY из OpenMVG): вращение одним пальцем, приближение двумя. */
public class PointCloudActivity extends Activity {

    static final String EXTRA_PLY = "ply";

    private CloudView view;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        CloudView.Cloud c;
        try {
            c = CloudView.loadPly(getIntent().getStringExtra(EXTRA_PLY));
        } catch (Throwable t) {
            TextView tv = new TextView(this);
            tv.setText("Не смог открыть облако точек: " + t);
            setContentView(tv);
            return;
        }
        FrameLayout root = new FrameLayout(this);
        view = new CloudView(this, false);
        view.setCloud(c);
        root.addView(view);
        TextView label = new TextView(this);
        label.setText("Точек: " + (c.n - c.cams) + ", положений камеры: " + c.cams
                + "\nЗелёные квадраты — где стояла камера. Палец — вращать, два пальца — приблизить.");
        label.setTextColor(0xffffffff);
        label.setShadowLayer(3, 0, 0, 0xff000000);
        label.setPadding(24, 120, 24, 24);
        root.addView(label);
        setContentView(root);
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (view != null) view.onResume();
    }

    @Override
    protected void onPause() {
        if (view != null) view.onPause();
        super.onPause();
    }
}
