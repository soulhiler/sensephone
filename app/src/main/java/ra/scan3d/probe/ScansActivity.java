package ra.scan3d.probe;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.PendingIntent;
import android.content.ClipData;
import android.content.ContentUris;
import android.content.Intent;
import android.database.Cursor;
import android.graphics.Typeface;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.provider.MediaStore;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.BufferedInputStream;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Список сканов: у каждого своя папка Загрузки/Scan3D/<номер_дата_время> — модель, архив для разбора, снимки
 * (если делали), расчёт по снимкам (если запускали). Отсюда модель можно посмотреть, отправить, удалить скан.
 */
public class ScansActivity extends Activity {

    private static final int REQ_DELETE = 51;

    private LinearLayout list;
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private final Handler ui = new Handler(Looper.getMainLooper());

    static final class Item {
        String name, rel;
        Uri uri;
        long size;
    }

    static final class Scan {
        String name;
        long added;                                  // когда появился последний файл (для порядка)
        final List<Item> files = new ArrayList<>();  // все файлы скана, со вложенными папками старых сканов
        Item model, razbor, photos, raschet;
        final List<Item> oldDebug = new ArrayList<>(); // журнал и кадры старых сканов (до 0.18 лежали отдельно)
        int tris = -1;

        long bytes() {
            long s = 0;
            for (Item i : files) s += i.size;
            return s;
        }

        long debugBytes() {
            long s = razbor != null ? razbor.size : 0;
            for (Item i : oldDebug) s += i.size;
            return s;
        }
    }

    /** «013_03.12.2026_09-30» → «№13 · 03.12.2026 09:30»; старое «scan_20261203_071049» → «03.12.2026 07:10». */
    static String title(String name) {
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("^(\\d+)_(\\d\\d\\.\\d\\d\\.\\d{4})_(\\d\\d)-(\\d\\d)").matcher(name);
        if (m.find()) return "№" + Integer.parseInt(m.group(1)) + " · " + m.group(2) + " " + m.group(3) + ":" + m.group(4);
        m = java.util.regex.Pattern.compile("^scan_(\\d{4})(\\d\\d)(\\d\\d)_(\\d\\d)(\\d\\d)").matcher(name);
        if (m.find()) return m.group(3) + "." + m.group(2) + "." + m.group(1) + " " + m.group(4) + ":" + m.group(5);
        return name;
    }

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(8);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            v.setPadding(pad + insets.getSystemWindowInsetLeft(), pad + insets.getSystemWindowInsetTop(),
                    pad + insets.getSystemWindowInsetRight(), pad + insets.getSystemWindowInsetBottom());
            return insets;
        });
        TextView title = new TextView(this);
        title.setText("Сканы");
        title.setTextSize(18);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        root.addView(title);
        TextView hint = new TextView(this);
        hint.setText("Каждый скан — папка Загрузки/Scan3D/<номер_дата_время>: модель (…_model.ply), архив для разбора "
                + "(…_razbor.zip), снимки (…_photos.zip), если делали.");
        hint.setPadding(0, dp(4), 0, dp(8));
        root.addView(hint);
        // что сейчас делается после съёмки: файлы этого скана ещё допишутся
        busy = new TextView(this);
        busy.setTypeface(Typeface.DEFAULT_BOLD);
        busy.setPadding(0, 0, 0, dp(8));
        busy.setVisibility(View.GONE);
        root.addView(busy);
        ScrollView sc = new ScrollView(this);
        list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        sc.addView(list);
        root.addView(sc, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        setContentView(root);
    }

    @Override
    protected void onResume() {
        super.onResume();
        reload();
        ui.post(busyTick);
    }

    @Override
    protected void onPause() {
        ui.removeCallbacks(busyTick);
        super.onPause();
    }

    private TextView busy;
    private boolean wasBusy;
    /** Раз в секунду: идёт ли работа после съёмки; когда закончилась — список заново (появились файлы). */
    private final Runnable busyTick = new Runnable() {
        @Override
        public void run() {
            boolean b = CaptureActivity.afterScan;
            if (b) {
                String n = CaptureActivity.busyName, note = CaptureActivity.workNote;
                busy.setText("Скан " + title(n) + " ещё обрабатывается" + (note.isEmpty() ? "" : ": " + note)
                        + CaptureActivity.busyElapsed() + ". Его файлы допишутся — список обновится сам."
                        + (CaptureActivity.activeRefine != null ? " Прервать уточнение — дважды «Старт» на экране съёмки." : ""));
                busy.setVisibility(View.VISIBLE);
            } else {
                busy.setVisibility(View.GONE);
                if (wasBusy) reload();
            }
            wasBusy = b;
            ui.postDelayed(this, 1000);
        }
    };

    @Override
    protected void onDestroy() {
        worker.shutdown();
        super.onDestroy();
    }

    private void reload() {
        worker.execute(() -> {
            List<Scan> s = load();
            ui.post(() -> show(s));
        });
    }

    // ================================================================ список

    private List<Scan> load() {
        Map<String, Scan> m = new HashMap<>();
        String[] proj = {MediaStore.MediaColumns._ID, MediaStore.MediaColumns.DISPLAY_NAME, MediaStore.MediaColumns.RELATIVE_PATH,
                MediaStore.MediaColumns.SIZE, MediaStore.MediaColumns.DATE_ADDED};
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?", new String[]{"Download/Scan3D/%"}, null)) {
            while (c != null && c.moveToNext()) {
                String rel = c.getString(2);
                if (rel == null) continue;
                String[] parts = rel.split("/");
                if (parts.length < 3 || parts[2].equals("probe")) continue;
                String name = parts[2];
                Scan s = m.get(name);
                if (s == null) {
                    s = new Scan();
                    s.name = name;
                    m.put(name, s);
                }
                Item it = new Item();
                it.name = c.getString(1);
                it.rel = rel;
                it.uri = ContentUris.withAppendedId(MediaStore.Downloads.EXTERNAL_CONTENT_URI, c.getLong(0));
                it.size = c.getLong(3);
                s.added = Math.max(s.added, c.getLong(4));
                s.files.add(it);
                if (it.name == null) continue;
                final boolean top = parts.length == 3;
                if (top && (it.name.endsWith("_model.ply") || (it.name.equals("live_model.ply") && s.model == null))) s.model = it;
                else if (top && it.name.endsWith("_razbor.zip")) s.razbor = it;
                else if (top && it.name.endsWith("photos.zip")) s.photos = it;
                else if (top && it.name.endsWith("_raschet.zip")) s.raschet = it;
                else if (top && Arrays.asList("live_log.txt", "live_kf.zip", "trajectory.csv").contains(it.name)) s.oldDebug.add(it);
            }
        } catch (Throwable ignored) {
        }
        for (Scan s : m.values()) {
            if (s.model == null) continue;
            try (InputStream in = new BufferedInputStream(getContentResolver().openInputStream(s.model.uri), 4096)) {
                s.tris = Ply.head(in).faces;
            } catch (Throwable ignored) {
            }
        }
        List<Scan> out = new ArrayList<>(m.values());
        out.sort((a, b) -> Long.compare(b.added, a.added)); // новые сверху
        return out;
    }

    private void show(List<Scan> scans) {
        list.removeAllViews();
        if (scans.isEmpty()) {
            TextView t = new TextView(this);
            t.setText("Сканов пока нет. (Сканы, сделанные до переустановки приложения, ему не видны — они остались в "
                    + "Загрузки/Scan3D.)");
            list.addView(t);
            return;
        }
        for (Scan s : scans) {
            LinearLayout card = new LinearLayout(this);
            card.setOrientation(LinearLayout.VERTICAL);
            card.setPadding(0, dp(6), 0, dp(10));
            TextView name = new TextView(this);
            name.setText(title(s.name));
            name.setTypeface(Typeface.DEFAULT_BOLD);
            name.setTextSize(16);
            card.addView(name);
            StringBuilder sb = new StringBuilder();
            if (s.model != null)
                sb.append("модель: ").append(s.tris >= 0 ? Ply.count(s.tris, "треугольников") + ", " : "").append(mb(s.model.size));
            else sb.append("модели нет");
            if (s.debugBytes() > 0) sb.append("\nдля разбора: ").append(mb(s.debugBytes()));
            if (s.photos != null) sb.append("\nснимки: ").append(mb(s.photos.size));
            if (s.raschet != null) sb.append("\nрасчёт по снимкам: ").append(mb(s.raschet.size));
            sb.append("\nвсего в папке: ").append(mb(s.bytes()));
            TextView t = new TextView(this);
            t.setText(sb);
            card.addView(t);
            LinearLayout row = new LinearLayout(this);
            Button bView = new Button(this);
            bView.setText("Смотреть");
            bView.setEnabled(s.model != null);
            bView.setOnClickListener(v -> startActivity(new Intent(this, ModelActivity.class).setData(s.model.uri)
                    .putExtra(ModelActivity.EXTRA_TITLE, "Скан " + title(s.name))));
            Button bSend = new Button(this);
            bSend.setText("Отправить");
            bSend.setOnClickListener(v -> askShare(s));
            Button bDel = new Button(this);
            bDel.setText("Удалить");
            bDel.setOnClickListener(v -> askDelete(s));
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
            row.addView(bView, lp);
            row.addView(bSend, new LinearLayout.LayoutParams(lp));
            row.addView(bDel, new LinearLayout.LayoutParams(lp));
            card.addView(row);
            if (s.razbor != null && s.model != null) {   // с 0.27: уточнить заново по кадрам из архива разбора
                Button bRe = new Button(this);
                bRe.setText("Уточнить заново (по кадрам из архива)");
                bRe.setAllCaps(false);
                bRe.setOnClickListener(v -> askRerefine(s));
                card.addView(bRe);
            }
            list.addView(card);
        }
    }

    // ================================================================ уточнить заново

    private void askRerefine(Scan s) {
        if (CaptureActivity.afterScan) {
            Toast.makeText(this, "Сейчас обрабатывается скан " + title(CaptureActivity.busyName) + " — дождитесь конца", Toast.LENGTH_LONG).show();
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("Уточнить скан " + title(s.name) + " заново?")
                .setMessage("Кадры и журнал возьмутся из архива разбора, расчёт — как в этой версии приложения. "
                        + "Обычно 1–3 минуты, на трудной сцене — до 10. Если выйдет, модель в "
                        + "папке скана заменится уточнённой, а прежняя ляжет в архив разбора. Новая съёмка в это время не "
                        + "начинается; прервать — дважды «Старт» на экране съёмки.")
                .setPositiveButton("Уточнить", (d, w) -> {
                    if (!Rerefine.start(this, s.name, s.razbor.uri, s.model.uri))
                        Toast.makeText(this, "Сейчас уже идёт обработка — дождитесь конца", Toast.LENGTH_LONG).show();
                    else
                        Toast.makeText(this, "Уточняю скан " + title(s.name) + " заново — ход виден вверху списка", Toast.LENGTH_SHORT).show();
                })
                .setNegativeButton("Отмена", null)
                .show();
    }

    // ================================================================ отправить

    private void askShare(Scan s) {
        List<String> labels = new ArrayList<>();
        List<Runnable> acts = new ArrayList<>();
        if (s.model != null) {
            labels.add("Модель (" + mb(s.model.size) + ")");
            acts.add(() -> share(s, uris(s.model), "3D-модель"));
        }
        if (s.debugBytes() > 0) {
            List<Item> d = new ArrayList<>();
            if (s.model != null) d.add(s.model);
            if (s.razbor != null) d.add(s.razbor);
            d.addAll(s.oldDebug);
            long sz = 0;
            for (Item i : d) sz += i.size;
            labels.add("Для разбора: модель и архив (" + mb(sz) + ")");
            acts.add(() -> share(s, uris(d.toArray(new Item[0])), "данные скана для разбора"));
        }
        labels.add("Вся папка скана (" + mb(s.bytes()) + ")");
        acts.add(() -> share(s, uris(s.files.toArray(new Item[0])), "все файлы скана"));
        new AlertDialog.Builder(this)
                .setTitle("Отправить: скан " + title(s.name))
                .setItems(labels.toArray(new String[0]), (d, w) -> acts.get(w).run())
                .setNegativeButton("Отмена", null)
                .show();
    }

    private static ArrayList<Uri> uris(Item... items) {
        ArrayList<Uri> u = new ArrayList<>();
        for (Item i : items) u.add(i.uri);
        return u;
    }

    private void share(Scan s, ArrayList<Uri> uris, String what) {
        if (uris.isEmpty()) return;
        Intent i;
        if (uris.size() == 1) {
            i = new Intent(Intent.ACTION_SEND);
            i.putExtra(Intent.EXTRA_STREAM, uris.get(0));
        } else {
            i = new Intent(Intent.ACTION_SEND_MULTIPLE);
            i.putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris);
        }
        i.setType("application/octet-stream");
        i.putExtra(Intent.EXTRA_SUBJECT, "Scan3D: " + what + ", скан " + title(s.name));
        if (what.startsWith("3D"))
            i.putExtra(Intent.EXTRA_TEXT, "Скан " + title(s.name) + ". Формат PLY: открывается в MeshLab, CloudCompare, Blender. "
                    + "Размеры в метрах (масштаб примерный — по фокусу камеры).");
        ClipData cd = ClipData.newRawUri("", uris.get(0));
        for (int k = 1; k < uris.size(); k++) cd.addItem(new ClipData.Item(uris.get(k)));
        i.setClipData(cd);
        i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
        try {
            startActivity(Intent.createChooser(i, "Отправить " + what));
        } catch (Throwable t) {
            new AlertDialog.Builder(this).setMessage("Не нашлось, чем отправить: " + t.getMessage()).setPositiveButton("OK", null).show();
        }
    }

    // ================================================================ удалить

    private void askDelete(Scan s) {
        new AlertDialog.Builder(this)
                .setTitle("Удалить скан " + title(s.name) + "?")
                .setMessage("Удалится вся его папка в Загрузки/Scan3D (" + mb(s.bytes()) + "). Вернуть будет нельзя.")
                .setPositiveButton("Удалить", (d, w) -> worker.execute(() -> delete(s)))
                .setNegativeButton("Отмена", null)
                .show();
    }

    private void delete(Scan s) {
        List<Uri> notMine = new ArrayList<>();
        for (Item i : s.files) {
            try {
                getContentResolver().delete(i.uri, null, null);
            } catch (SecurityException e) { // файл от прежней установки приложения — нужно согласие
                notMine.add(i.uri);
            } catch (Throwable ignored) {
            }
        }
        if (!notMine.isEmpty() && Build.VERSION.SDK_INT >= 30) {
            ui.post(() -> {
                try {
                    PendingIntent pi = MediaStore.createDeleteRequest(getContentResolver(), notMine);
                    startIntentSenderForResult(pi.getIntentSender(), REQ_DELETE, null, 0, 0, 0);
                } catch (Throwable t) {
                    reload();
                }
            });
        } else {
            reload();
        }
    }

    @Override
    protected void onActivityResult(int req, int res, Intent data) {
        super.onActivityResult(req, res, data);
        if (req == REQ_DELETE) reload();
    }

    static String mb(long b) {
        if (b >= 1 << 20) return String.format(Locale.US, "%.1f МБ", b / 1048576.0);
        return String.format(Locale.US, "%d КБ", Math.max(1, b / 1024));
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density + 0.5f);
    }
}
