package ra.scan3d.probe;

import android.content.ContentProvider;
import android.content.ContentValues;
import android.content.Context;
import android.database.Cursor;
import android.database.MatrixCursor;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.provider.OpenableColumns;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;

/**
 * Отдаёт другим приложениям (почте, мессенджерам) файлы из папки приложения files/scans — данные для разбора
 * съёмки. Только чтение и только по ссылке, которую приложение само выдало вместе с правом на чтение.
 * (Свой маленький вместо FileProvider из androidx: библиотек androidx в проекте нет.)
 */
public class ShareProvider extends ContentProvider {

    static final String AUTH = "ra.scan3d.probe.share";

    /** Ссылка на файл из files/scans/…; null — если файл не оттуда. */
    static Uri uriFor(Context c, File f) {
        try {
            String root = new File(c.getFilesDir(), "scans").getCanonicalPath() + File.separator;
            String p = f.getCanonicalPath();
            if (!p.startsWith(root)) return null;
            return new Uri.Builder().scheme("content").authority(AUTH).appendPath("scans")
                    .appendEncodedPath(Uri.encode(p.substring(root.length()), "/")).build();
        } catch (IOException e) {
            return null;
        }
    }

    private File fileOf(Uri u) throws FileNotFoundException {
        Context c = getContext();
        if (c == null || u.getPath() == null) throw new FileNotFoundException("нет файла");
        try {
            File root = new File(c.getFilesDir(), "scans");
            String rel = u.getPath();
            if (!rel.startsWith("/scans/")) throw new FileNotFoundException("не из папки съёмок");
            File f = new File(root, rel.substring("/scans/".length())).getCanonicalFile();
            if (!f.getPath().startsWith(root.getCanonicalPath() + File.separator) || !f.isFile())
                throw new FileNotFoundException("нет файла");
            return f;
        } catch (IOException e) {
            throw new FileNotFoundException(e.toString());
        }
    }

    @Override
    public boolean onCreate() {
        return true;
    }

    @Override
    public Cursor query(Uri uri, String[] projection, String selection, String[] selectionArgs, String sortOrder) {
        File f;
        try {
            f = fileOf(uri);
        } catch (FileNotFoundException e) {
            return null;
        }
        String[] cols = projection != null ? projection : new String[]{OpenableColumns.DISPLAY_NAME, OpenableColumns.SIZE};
        MatrixCursor c = new MatrixCursor(cols, 1);
        Object[] row = new Object[cols.length];
        for (int i = 0; i < cols.length; i++) {
            if (OpenableColumns.DISPLAY_NAME.equals(cols[i])) row[i] = f.getName();
            else if (OpenableColumns.SIZE.equals(cols[i])) row[i] = f.length();
        }
        c.addRow(row);
        return c;
    }

    @Override
    public String getType(Uri uri) {
        String p = uri.getPath() == null ? "" : uri.getPath();
        if (p.endsWith(".txt") || p.endsWith(".csv")) return "text/plain";
        if (p.endsWith(".zip")) return "application/zip";
        return "application/octet-stream";
    }

    @Override
    public ParcelFileDescriptor openFile(Uri uri, String mode) throws FileNotFoundException {
        if (mode != null && !mode.equals("r")) throw new FileNotFoundException("только чтение");
        return ParcelFileDescriptor.open(fileOf(uri), ParcelFileDescriptor.MODE_READ_ONLY);
    }

    @Override
    public Uri insert(Uri uri, ContentValues values) {
        throw new UnsupportedOperationException();
    }

    @Override
    public int delete(Uri uri, String selection, String[] selectionArgs) {
        throw new UnsupportedOperationException();
    }

    @Override
    public int update(Uri uri, ContentValues values, String selection, String[] selectionArgs) {
        throw new UnsupportedOperationException();
    }
}
