package ra.scan3d.probe;

import android.app.Activity;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.TextView;

import java.io.BufferedInputStream;
import java.io.InputStream;
import java.util.Locale;

/** Просмотр готовой модели (сетка PLY): палец — вращать, два пальца — ближе/дальше. */
public class ModelActivity extends Activity {

    static final String EXTRA_TITLE = "title";

    private LiveView view;
    private TextView label;
    private boolean studied;
    private final Handler ui = new Handler(Looper.getMainLooper());

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        FrameLayout root = new FrameLayout(this);
        view = new LiveView(this);
        view.setShowBox(false);
        view.setFollow(false);
        root.addView(view);
        label = new TextView(this);
        label.setTextColor(0xffffffff);
        label.setShadowLayer(3, 0, 0, 0xff000000);
        label.setPadding(24, 24, 24, 24);
        String title = getIntent().getStringExtra(EXTRA_TITLE);
        label.setText((title != null ? title + "\n" : "") + "читаю модель…");
        root.addView(label);
        Button bColor = new Button(this);
        bColor.setText("Изучено");
        bColor.setOnClickListener(v -> {
            studied = !studied;
            view.setStudied(studied);
            bColor.setText(studied ? "Цвет" : "Изучено");
        });
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(FrameLayout.LayoutParams.WRAP_CONTENT,
                FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM | Gravity.END);
        lp.setMargins(24, 24, 24, 48);
        root.addView(bColor, lp);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            label.setPadding(24 + insets.getSystemWindowInsetLeft(), 24 + insets.getSystemWindowInsetTop(), 24, 24);
            // кнопка — над полосой навигации, иначе её перекрывают системные кнопки
            FrameLayout.LayoutParams l2 = (FrameLayout.LayoutParams) bColor.getLayoutParams();
            l2.setMargins(24, 24, 24 + insets.getSystemWindowInsetRight(), 24 + insets.getSystemWindowInsetBottom());
            bColor.setLayoutParams(l2);
            return insets;
        });
        setContentView(root);
        final Uri u = getIntent().getData();
        new Thread(() -> {
            try (InputStream in = new BufferedInputStream(getContentResolver().openInputStream(u), 1 << 16)) {
                Ply.Mesh m = Ply.mesh(in);
                view.setVolume(m.box);
                view.setMesh(m.v, m.f);
                ui.post(() -> label.setText((title != null ? title + "\n" : "")
                        + Ply.count(m.nf, "треугольников") + String.format(Locale.US, ", размер %.0f см\n", m.box[3] * 100)
                        + "Палец — вращать, два пальца — ближе/дальше."));
            } catch (Throwable t) {
                ui.post(() -> label.setText("Не смог открыть модель: " + t.getMessage()));
            }
        }, "model-read").start();
    }

    @Override
    protected void onResume() {
        super.onResume();
        view.onResume();
    }

    @Override
    protected void onPause() {
        view.onPause();
        super.onPause();
    }
}
