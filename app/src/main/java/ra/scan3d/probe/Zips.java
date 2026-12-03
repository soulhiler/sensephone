package ra.scan3d.probe;

import android.content.ContentValues;
import android.content.Context;
import android.graphics.Bitmap;
import android.net.Uri;
import android.provider.MediaStore;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.List;
import java.util.Locale;
import java.util.zip.Deflater;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;
import java.util.zip.ZipOutputStream;

/**
 * Один архив в папку скана в Загрузках из нескольких источников: файлов, текста, записей другого архива.
 * Кадры PPM по желанию перекладываются в JPEG (в 5–10 раз меньше, для разбора хватает).
 */
final class Zips {

    static final class Item {
        final String name;     // имя внутри архива (можно с папкой: kf/…)
        final File file;       // либо файл
        final byte[] data;     // либо готовые байты
        final File innerZip;   // либо все записи этого архива (кладутся в папку name/)
        final boolean jpeg;    // PPM → JPEG

        private Item(String name, File file, byte[] data, File innerZip, boolean jpeg) {
            this.name = name;
            this.file = file;
            this.data = data;
            this.innerZip = innerZip;
            this.jpeg = jpeg;
        }

        static Item file(String name, File f) {
            return new Item(name, f, null, null, false);
        }

        static Item frame(String name, File ppm) {
            return new Item(name, ppm, null, null, true);
        }

        static Item text(String name, String s) {
            return new Item(name, null, s.getBytes(java.nio.charset.StandardCharsets.UTF_8), null, false);
        }

        static Item zipContents(String dir, File zip) {
            return new Item(dir, null, null, zip, true);
        }
    }

    /** Записать архив в Загрузки (relPath — «Download/Scan3D/<скан>»). null — удалось; иначе — что пошло не так. */
    static String toDownloads(Context c, String relPath, String zipName, List<Item> items) {
        String[] err = new String[1];
        return toDownloadsUri(c, relPath, zipName, items, err) != null ? null : err[0];
    }

    /** Архив в Загрузки; Uri — чтобы потом переписать его тем же файлом (rewrite). Ошибка — в err[0]. */
    static Uri toDownloadsUri(Context c, String relPath, String zipName, List<Item> items, String[] err) {
        Uri u = null;
        try {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, zipName);
            v.put(MediaStore.MediaColumns.MIME_TYPE, "application/zip");
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, relPath);
            u = c.getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (u == null) throw new java.io.IOException("Загрузки не приняли файл");
            try (OutputStream os = c.getContentResolver().openOutputStream(u)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                writeZip(os, items);
            }
            return u;
        } catch (Throwable t) {
            if (u != null) {
                try {
                    c.getContentResolver().delete(u, null, null);
                } catch (Throwable ignored) {
                }
            }
            err[0] = t.toString();
            return null;
        }
    }

    /**
     * Переписать уже сохранённый архив новым содержимым (тот же файл в Загрузках). Сначала архив целиком
     * собирается во временный файл — прежний трогается только когда новый готов. Ошибка — строкой, иначе null.
     */
    static String rewrite(Context c, Uri u, List<Item> items) {
        File tmp = new File(c.getCacheDir(), "rewrite_" + System.nanoTime() + ".zip");
        try {
            try (OutputStream os = new java.io.FileOutputStream(tmp)) {
                writeZip(os, items);
            }
            try (OutputStream os = c.getContentResolver().openOutputStream(u, "wt"); InputStream in = new FileInputStream(tmp)) {
                if (os == null) throw new java.io.IOException("нет потока записи");
                byte[] buf = new byte[1 << 16];
                int r;
                while ((r = in.read(buf)) > 0) os.write(buf, 0, r);
            }
            return null;
        } catch (Throwable t) {
            return t.toString();
        } finally {
            //noinspection ResultOfMethodCallIgnored
            tmp.delete();
        }
    }

    private static void writeZip(OutputStream os, List<Item> items) throws java.io.IOException {
        ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(os, 1 << 16));
        byte[] buf = new byte[1 << 16];
        for (Item it : items) {
            if (it.innerZip != null) {
                if (!it.innerZip.exists()) continue;
                try (ZipInputStream zi = new ZipInputStream(new BufferedInputStream(new FileInputStream(it.innerZip), 1 << 16))) {
                    ZipEntry e;
                    while ((e = zi.getNextEntry()) != null) {
                        if (e.isDirectory()) continue;
                        String n = new File(e.getName()).getName();
                        byte[] d = readAll(zi);
                        put(z, it.name + "/" + n, d, it.jpeg && n.endsWith(".ppm"));
                    }
                }
                continue;
            }
            if (it.data != null) {
                put(z, it.name, it.data, false);
                continue;
            }
            if (it.file == null || !it.file.exists()) continue;
            if (it.jpeg) {
                try (InputStream in = new FileInputStream(it.file)) {
                    put(z, it.name, readAll(in), true);
                }
                continue;
            }
            z.setLevel(isPacked(it.name) ? Deflater.NO_COMPRESSION : Deflater.BEST_SPEED);
            z.putNextEntry(new ZipEntry(it.name));
            try (InputStream in = new FileInputStream(it.file)) {
                int r;
                while ((r = in.read(buf)) > 0) z.write(buf, 0, r);
            }
            z.closeEntry();
        }
        z.finish();
        z.flush();
    }

    private static boolean isPacked(String n) {
        String s = n.toLowerCase(Locale.US);
        return s.endsWith(".jpg") || s.endsWith(".jpeg") || s.endsWith(".zip") || s.endsWith(".png");
    }

    /** Запись в архив; кадр PPM — по желанию как JPEG (имя .ppm → .jpg). */
    private static void put(ZipOutputStream z, String name, byte[] d, boolean ppmToJpeg) throws java.io.IOException {
        if (ppmToJpeg) {
            byte[] j = ppmToJpeg(d);
            if (j != null) {
                z.setLevel(Deflater.NO_COMPRESSION);
                z.putNextEntry(new ZipEntry(name.substring(0, name.length() - 4) + ".jpg"));
                z.write(j);
                z.closeEntry();
                return;
            }
        }
        z.setLevel(isPacked(name) ? Deflater.NO_COMPRESSION : Deflater.BEST_SPEED);
        z.putNextEntry(new ZipEntry(name));
        z.write(d);
        z.closeEntry();
    }

    /** PPM (P6, 8 бит) → JPEG; null — не PPM. */
    static byte[] ppmToJpeg(byte[] p) {
        try {
            int pos = 0;
            String[] tok = new String[4];
            int nt = 0;
            while (nt < 4 && pos < p.length) {
                while (pos < p.length && Character.isWhitespace(p[pos])) pos++;
                if (pos < p.length && p[pos] == '#') {
                    while (pos < p.length && p[pos] != '\n') pos++;
                    continue;
                }
                int s = pos;
                while (pos < p.length && !Character.isWhitespace(p[pos])) pos++;
                tok[nt++] = new String(p, s, pos - s, java.nio.charset.StandardCharsets.US_ASCII);
            }
            if (nt < 4 || !tok[0].equals("P6") || !tok[3].equals("255")) return null;
            pos++; // один пробел после шапки
            int w = Integer.parseInt(tok[1]), h = Integer.parseInt(tok[2]);
            if (w <= 0 || h <= 0 || pos + (long) w * h * 3 > p.length) return null;
            int[] px = new int[w * h];
            for (int i = 0; i < w * h; i++) {
                int o = pos + i * 3;
                px[i] = 0xff000000 | ((p[o] & 0xff) << 16) | ((p[o + 1] & 0xff) << 8) | (p[o + 2] & 0xff);
            }
            Bitmap bm = Bitmap.createBitmap(px, w, h, Bitmap.Config.ARGB_8888);
            ByteArrayOutputStream bos = new ByteArrayOutputStream(64 * 1024);
            bm.compress(Bitmap.CompressFormat.JPEG, 92, bos);
            bm.recycle();
            return bos.toByteArray();
        } catch (Throwable t) {
            return null;
        }
    }

    static byte[] readAll(InputStream in) throws java.io.IOException {
        ByteArrayOutputStream bos = new ByteArrayOutputStream();
        byte[] b = new byte[1 << 16];
        int n;
        while ((n = in.read(b)) > 0) bos.write(b, 0, n);
        return bos.toByteArray();
    }

    /** Один файл из архива (по имени без папки); null — нет. */
    static byte[] entry(InputStream zipStream, String want) throws java.io.IOException {
        try (ZipInputStream zi = new ZipInputStream(new BufferedInputStream(zipStream, 1 << 16))) {
            ZipEntry e;
            while ((e = zi.getNextEntry()) != null) {
                if (!e.isDirectory() && new File(e.getName()).getName().equals(want)) return readAll(zi);
            }
        }
        return null;
    }
}
