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
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.BufferedInputStream;
import java.io.File;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Список сканов: модель и облако точек лежат в Загрузки/Scan3D/<скан>/, данные для разбора — в папке приложения
 * (последние несколько сканов). Отсюда модель можно посмотреть, отправить почтой или в мессенджер, удалить.
 */
public class ScansActivity extends Activity {

    private static final int REQ_DELETE = 51;

    private LinearLayout list;
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private final Handler ui = new Handler(Looper.getMainLooper());

    static final class Item {
        String name;
        Uri uri;
        long size;
    }

    static final class Scan {
        String name;
        final List<Item> pub = new ArrayList<>();   // в Загрузках
        File debug;                                   // данные для разбора в папке приложения; null — нет
        long debugBytes;
        Item model, points, photos;
        int tris = -1, pts = -1;

        String title() {
            return name.replace("scan_", "").replaceFirst("(\\d{4})(\\d{2})(\\d{2})_(\\d{2})(\\d{2})(\\d{2})", "$3.$2.$1 $4:$5");
        }

        long pubBytes() {
            long s = 0;
            for (Item i : pub) s += i.size;
            return s;
        }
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
        hint.setText("Модель (сетка .ply) и облако точек — в Загрузки/Scan3D. Данные для разбора (журнал, кадры) — "
                + "в папке приложения, у последних " + CaptureActivity.KEEP_DEBUG + " сканов.");
        hint.setPadding(0, dp(4), 0, dp(8));
        root.addView(hint);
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
    }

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
        Map<String, Scan> m = new TreeMap<>((a, b) -> b.compareTo(a)); // новые сверху (в имени дата и время)
        String[] proj = {MediaStore.MediaColumns._ID, MediaStore.MediaColumns.DISPLAY_NAME, MediaStore.MediaColumns.RELATIVE_PATH,
                MediaStore.MediaColumns.SIZE};
        try (Cursor c = getContentResolver().query(MediaStore.Downloads.EXTERNAL_CONTENT_URI, proj,
                MediaStore.MediaColumns.RELATIVE_PATH + " LIKE ?", new String[]{"Download/Scan3D/scan%"}, null)) {
            while (c != null && c.moveToNext()) {
                String rel = c.getString(2);
                if (rel == null) continue;
                String[] parts = rel.split("/");
                if (parts.length < 3) continue;
                String name = parts[2];
                Scan s = m.get(name);
                if (s == null) {
                    s = new Scan();
                    s.name = name;
                    m.put(name, s);
                }
                Item it = new Item();
                it.name = c.getString(1);
                it.uri = ContentUris.withAppendedId(MediaStore.Downloads.EXTERNAL_CONTENT_URI, c.getLong(0));
                it.size = c.getLong(3);
                s.pub.add(it);
                if (it.name == null) continue;
                if (it.name.endsWith("_model.ply") || (it.name.equals("live_model.ply") && s.model == null)) s.model = it;
                else if (it.name.endsWith("_points.ply") || (it.name.equals("live_points.ply") && s.points == null)) s.points = it;
                else if (it.name.equals("photos.zip")) s.photos = it;
            }
        } catch (Throwable ignored) {
        }
        File[] dd = new File(getFilesDir(), "scans").listFiles(File::isDirectory);
        if (dd != null) {
            for (File d : dd) {
                Scan s = m.get(d.getName());
                if (s == null) {
                    s = new Scan();
                    s.name = d.getName();
                    m.put(s.name, s);
                }
                s.debug = d;
                File[] fl = d.listFiles(File::isFile);
                if (fl != null) for (File f : fl) s.debugBytes += f.length();
            }
        }
        for (Scan s : m.values()) {
            if (s.model != null) {
                Ply.Head h = head(s.model.uri);
                if (h != null) s.tris = h.faces;
            }
            if (s.points != null) {
                Ply.Head h = head(s.points.uri);
                if (h != null) s.pts = h.vertices;
            }
        }
        return new ArrayList<>(m.values());
    }

    private Ply.Head head(Uri u) {
        try (InputStream in = new BufferedInputStream(getContentResolver().openInputStream(u), 4096)) {
            return Ply.head(in);
        } catch (Throwable t) {
            return null;
        }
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
            TextView t = new TextView(this);
            StringBuilder sb = new StringBuilder();
            if (s.model != null)
                sb.append("модель: ").append(s.tris >= 0 ? Ply.count(s.tris, "треугольников") + ", " : "").append(mb(s.model.size));
            else sb.append("модели нет");
            if (s.points != null) sb.append("\nоблако точек: ").append(s.pts >= 0 ? Ply.count(s.pts, "точек") + ", " : "")
                    .append(mb(s.points.size));
            if (s.photos != null) sb.append("\nснимки: ").append(mb(s.photos.size));
            long extra = s.pubBytes() - (s.model != null ? s.model.size : 0) - (s.points != null ? s.points.size : 0)
                    - (s.photos != null ? s.photos.size : 0);
            if (s.debug != null || extra > 0)
                sb.append("\nдля разбора: ").append(mb(s.debugBytes + Math.max(0, extra)));
            TextView name = new TextView(this);
            name.setText(s.title());
            name.setTypeface(Typeface.DEFAULT_BOLD);
            name.setTextSize(16);
            card.addView(name);
            t.setText(sb);
            card.addView(t);
            LinearLayout row = new LinearLayout(this);
            Button bView = new Button(this);
            bView.setText("Смотреть");
            bView.setEnabled(s.model != null);
            bView.setOnClickListener(v -> startActivity(new Intent(this, ModelActivity.class).setData(s.model.uri)
                    .putExtra(ModelActivity.EXTRA_TITLE, "Скан " + s.title())));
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
            list.addView(card);
        }
    }

    // ================================================================ отправить

    private void askShare(Scan s) {
        List<String> labels = new ArrayList<>();
        List<Runnable> acts = new ArrayList<>();
        if (s.model != null) {
            labels.add("Модель (" + mb(s.model.size) + ")");
            acts.add(() -> share(s, new ArrayList<>(Arrays.asList(s.model.uri)), "3D-модель"));
            if (s.points != null) {
                labels.add("Модель и облако точек (" + mb(s.model.size + s.points.size) + ")");
                acts.add(() -> share(s, new ArrayList<>(Arrays.asList(s.model.uri, s.points.uri)), "3D-модель и облако точек"));
            }
        }
        if (s.photos != null) {
            labels.add("Снимки (" + mb(s.photos.size) + ")");
            acts.add(() -> share(s, new ArrayList<>(Arrays.asList(s.photos.uri)), "снимки"));
        }
        labels.add("Всё для разбора (" + mb(s.pubBytes() + s.debugBytes) + ")");
        acts.add(() -> {
            ArrayList<Uri> u = new ArrayList<>();
            for (Item i : s.pub) u.add(i.uri);
            if (s.debug != null) {
                File[] fl = s.debug.listFiles(File::isFile);
                if (fl != null) {
                    Arrays.sort(fl);
                    for (File f : fl) {
                        Uri x = ShareProvider.uriFor(this, f);
                        if (x != null) u.add(x);
                    }
                }
            }
            if (u.isEmpty()) return;
            share(s, u, "данные съёмки для разбора");
        });
        new AlertDialog.Builder(this)
                .setTitle("Отправить: скан " + s.title())
                .setItems(labels.toArray(new String[0]), (d, w) -> acts.get(w).run())
                .setNegativeButton("Отмена", null)
                .show();
    }

    private void share(Scan s, ArrayList<Uri> uris, String what) {
        Intent i;
        if (uris.size() == 1) {
            i = new Intent(Intent.ACTION_SEND);
            i.putExtra(Intent.EXTRA_STREAM, uris.get(0));
        } else {
            i = new Intent(Intent.ACTION_SEND_MULTIPLE);
            i.putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris);
        }
        i.setType("application/octet-stream");
        i.putExtra(Intent.EXTRA_SUBJECT, "Scan3D: " + what + ", скан " + s.title());
        if (what.startsWith("3D"))
            i.putExtra(Intent.EXTRA_TEXT, "Скан " + s.title() + ". Формат PLY: открывается в MeshLab, CloudCompare, Blender. "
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
                .setTitle("Удалить скан " + s.title() + "?")
                .setMessage("Удалятся его файлы в Загрузки/Scan3D (" + mb(s.pubBytes()) + ") и данные для разбора в папке "
                        + "приложения (" + mb(s.debugBytes) + "). Вернуть будет нельзя.")
                .setPositiveButton("Удалить", (d, w) -> worker.execute(() -> delete(s)))
                .setNegativeButton("Отмена", null)
                .show();
    }

    private void delete(Scan s) {
        List<Uri> notMine = new ArrayList<>();
        for (Item i : s.pub) {
            try {
                getContentResolver().delete(i.uri, null, null);
            } catch (SecurityException e) { // файл от прежней установки приложения — нужно согласие
                notMine.add(i.uri);
            } catch (Throwable ignored) {
            }
        }
        if (s.debug != null) deleteRec(s.debug);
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

    private static void deleteRec(File f) {
        File[] l = f.listFiles();
        if (l != null) for (File c : l) deleteRec(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }

    private static String mb(long b) {
        if (b >= 1 << 20) return String.format(Locale.US, "%.1f МБ", b / 1048576.0);
        return String.format(Locale.US, "%d КБ", Math.max(1, b / 1024));
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density + 0.5f);
    }
}
