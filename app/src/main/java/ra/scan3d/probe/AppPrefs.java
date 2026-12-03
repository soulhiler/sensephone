package ra.scan3d.probe;

import android.content.Context;
import android.content.SharedPreferences;

/** Настройки приложения (экран «Настройки», с 0.22): хранятся на телефоне, действуют со следующей съёмки. */
final class AppPrefs {
    private AppPrefs() {
    }

    private static SharedPreferences sp(Context c) {
        return c.getSharedPreferences("settings", Context.MODE_PRIVATE);
    }

    /** Снимки во время живой съёмки (телефон сам снимает каждые 10°) — для точного «Расчёта». */
    static boolean photos(Context c) {
        return sp(c).getBoolean("photos", false);
    }

    static void setPhotos(Context c, boolean v) {
        sp(c).edit().putBoolean("photos", v).apply();
    }

    /** Уточнять модель после «Стоп»: положения по кадрам, глубина и модель заново (с 0.21). */
    static boolean refine(Context c) {
        return sp(c).getBoolean("refine", true);
    }

    static void setRefine(Context c, boolean v) {
        sp(c).edit().putBoolean("refine", v).apply();
    }
}
