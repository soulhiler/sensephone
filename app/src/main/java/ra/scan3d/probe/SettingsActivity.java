package ra.scan3d.probe;

import android.app.Activity;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.graphics.Typeface;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.view.View;
import android.widget.Button;
import android.widget.CompoundButton;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Switch;
import android.widget.TextView;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Настройки (с 0.22): всё, что выбирается до съёмки, — в одном месте; внизу — «О программе» с версией.
 * На экране съёмки остаётся то, что нужно по ходу съёмки: «Старт/Стоп», «Снимок», «Цвет/Изучено», а также
 * «Фонарик» (включают перед «Старт», когда света мало).
 */
public class SettingsActivity extends Activity {
    static final String RELEASES = "https://github.com/soulhiler/sensephone/releases";
    static final String CHANGELOG = "https://github.com/soulhiler/sensephone/blob/main/CHANGELOG.md";

    private LinearLayout root;
    private TextView calib;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        ScrollView sv = new ScrollView(this);
        root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(12);
        sv.setOnApplyWindowInsetsListener((v, insets) -> {
            v.setPadding(pad + insets.getSystemWindowInsetLeft(), pad + insets.getSystemWindowInsetTop(),
                    pad + insets.getSystemWindowInsetRight(), pad + insets.getSystemWindowInsetBottom());
            return insets;
        });
        sv.addView(root);

        TextView title = new TextView(this);
        title.setText("Настройки");
        title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setTextSize(20);
        root.addView(title);

        header("Съёмка");
        Switch sPhotos = toggle("Снимки во время съёмки — телефон сам снимает каждые 10° (замереть на миг). "
                + "Нужны для точного «Расчёта»; живая модель строится и без них.", AppPrefs.photos(this),
                (v, on) -> AppPrefs.setPhotos(this, on));
        if (!LiveFusion.available) {   // без своей библиотеки остаётся только съёмка снимками
            sPhotos.setChecked(true);
            sPhotos.setEnabled(false);
        }
        toggle("Уточнять модель после «Стоп» — положения по самим кадрам, глубина и модель заново "
                + "(минута-две). Выключено — сохраняется живая модель как есть.", AppPrefs.refine(this),
                (v, on) -> AppPrefs.setRefine(this, on));
        note("«Фонарик» и «Цвет/Изучено» — на экране съёмки: они нужны прямо перед ней и по ходу.");

        header("Калибровка");
        calib = new TextView(this);
        calib.setTextSize(14);
        root.addView(calib);
        button("Сбросить фокусное к заводскому", v -> {
            getSharedPreferences("calib", MODE_PRIVATE).edit().clear().apply();
            updateCalib();
        });
        updateCalib();

        header("Инструменты");
        button("Зонд камеры: камеры, датчики, опыты со вспышкой", v -> startActivity(new Intent(this, MainActivity.class)));
        button("Навести порядок: всё в Загрузки/Scan3D, снимки — архивами",
                v -> startActivity(new Intent(this, ProcessActivity.class).putExtra(ProcessActivity.EXTRA_CLEAN, true)));

        header("О программе");
        TextView about = new TextView(this);
        about.setTextSize(14);
        about.setTextIsSelectable(true);
        about.setText(aboutText());
        root.addView(about);
        button("Все версии и что нового (GitHub)", v -> open(RELEASES));
        button("Журнал изменений", v -> open(CHANGELOG));
        setContentView(sv);
    }

    private void updateCalib() {
        android.content.SharedPreferences sp = getSharedPreferences("calib", MODE_PRIVATE);
        float r = sp.getFloat("focal_ratio", 1f);
        int n = sp.getInt("focal_views", 0);
        calib.setText(r != 1f
                ? String.format(Locale.US, "Фокусное уточнено по снимкам прошлой съёмки: ×%.3f (по %d снимкам). "
                + "Применяется к живой модели.", r, n)
                : "Фокусное — заводское (по снимкам ещё не уточнялось).");
    }

    private String aboutText() {
        String ver = "?";
        long code = 0;
        try {
            PackageInfo pi = getPackageManager().getPackageInfo(getPackageName(), 0);
            ver = pi.versionName;
            code = pi.getLongVersionCode();
        } catch (Exception ignored) {
        }
        String sha = BuildConfig.BUILD_SHA.equals("local") ? "местная сборка" : "код " + BuildConfig.BUILD_SHA;
        String built = new SimpleDateFormat("dd.MM.yyyy HH:mm", Locale.US).format(new Date(BuildConfig.BUILD_TIME));
        String soc = Build.VERSION.SDK_INT >= 31 ? Build.SOC_MANUFACTURER + " " + Build.SOC_MODEL : Build.HARDWARE;
        File libs = new File(getApplicationInfo().nativeLibraryDir);
        boolean omvg = new File(libs, "libomvg_SfM.so").exists();
        String[] omvs = libs.list((d, n) -> n.startsWith("libomvs_"));
        return "Scan3D " + ver + " (сборка " + code + ", " + sha + ", собрана " + built + ")\n\n"
                + "Свой 3D-сканер на телефоне: живая модель по видео строится прямо во время съёмки, после «Стоп» "
                + "уточняется по самим кадрам; по снимкам — точный «Расчёт».\n\n"
                + "Телефон: " + Build.MANUFACTURER + " " + Build.MODEL + ", Android " + Build.VERSION.RELEASE
                + "; процессор " + soc + ", ядер " + Runtime.getRuntime().availableProcessors() + "\n"
                + "Живая модель: " + (LiveFusion.available ? "есть" : "нет (" + LiveFusion.loadError + ")") + "\n"
                + "Положения по кадрам и снимкам (OpenMVG): " + (omvg ? "есть" : "нет в этой сборке") + "\n"
                + "Плотное облако (OpenMVS): " + (omvs != null && omvs.length > 0 ? "есть" : "нет в этой сборке") + "\n\n"
                + "Файлы: Загрузки/Scan3D/<номер_дата_время> — модель, архив для разбора, снимки.";
    }

    private void open(String url) {
        try {
            startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse(url)));
        } catch (Exception ignored) {
        }
    }

    private void header(String s) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTypeface(Typeface.DEFAULT_BOLD);
        t.setTextSize(16);
        t.setPadding(0, dp(18), 0, dp(4));
        root.addView(t);
    }

    private void note(String s) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(12);
        t.setPadding(0, dp(4), 0, 0);
        root.addView(t);
    }

    private Switch toggle(String text, boolean on, CompoundButton.OnCheckedChangeListener l) {
        Switch s = new Switch(this);
        s.setText(text);
        s.setTextSize(14);
        s.setChecked(on);
        s.setPadding(0, dp(6), 0, dp(6));
        s.setOnCheckedChangeListener(l);
        root.addView(s);
        return s;
    }

    private void button(String text, View.OnClickListener l) {
        Button bt = new Button(this);
        bt.setAllCaps(false);
        bt.setText(text);
        bt.setOnClickListener(l);
        root.addView(bt);
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }
}
