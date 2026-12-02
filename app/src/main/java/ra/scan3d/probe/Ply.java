package ra.scan3d.probe;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Чтение PLY для просмотра модели в приложении: шапка (сколько вершин и треугольников) и сама сетка. */
final class Ply {

    /** Что написано в шапке. */
    static final class Head {
        String format = "";
        int vertices, faces;
        double[] up;     // «верх» модели (своя пометка Scan3D), null — нет
        final List<String> vProps = new ArrayList<>();  // свойства вершины: «тип имя»
        String faceCount = "uchar", faceIndex = "int";
        int headerBytes;
    }

    /** Сетка в виде для LiveView: на вершину 10 чисел (место, нормаль, цвет 0..1, изученность). */
    static final class Mesh {
        float[] v;
        int[] f;
        double[] box;    // центр (3), сторона, верх (3)
        int nv, nf;
    }

    /** Прочитать шапку (поток остаётся сразу после неё). */
    static Head head(InputStream in) throws IOException {
        Head h = new Head();
        ByteArrayOutputStream line = new ByteArrayOutputStream();
        String element = "";
        int total = 0;
        boolean first = true;
        while (true) {
            int b = in.read();
            if (b < 0) throw new IOException("файл оборвался в шапке");
            total++;
            if (total > 65536) throw new IOException("слишком длинная шапка");
            if (b != '\n') {
                line.write(b);
                continue;
            }
            String l = line.toString("UTF-8").trim();
            line.reset();
            if (first) {
                if (!l.equals("ply")) throw new IOException("не PLY");
                first = false;
                continue;
            }
            String[] t = l.split("\\s+");
            if (t.length == 0) continue;
            switch (t[0]) {
                case "format":
                    h.format = t.length > 1 ? t[1] : "";
                    break;
                case "comment":
                    if (t.length >= 5 && t[1].equals("scan3d") && t[2].equals("up")) {
                        try {
                            h.up = new double[]{Double.parseDouble(t[3]), Double.parseDouble(t[4]), Double.parseDouble(t[5])};
                        } catch (Exception ignored) {
                        }
                    }
                    break;
                case "element":
                    element = t.length > 1 ? t[1] : "";
                    int n = t.length > 2 ? Integer.parseInt(t[2]) : 0;
                    if (element.equals("vertex")) h.vertices = n;
                    else if (element.equals("face")) h.faces = n;
                    break;
                case "property":
                    if (element.equals("vertex") && t.length >= 3) h.vProps.add(t[1] + " " + t[2]);
                    else if (element.equals("face") && t.length >= 5 && t[1].equals("list")) {
                        h.faceCount = t[2];
                        h.faceIndex = t[3];
                    }
                    break;
                case "end_header":
                    h.headerBytes = total;
                    return h;
                default:
                    break;
            }
        }
    }

    private static int size(String type) {
        switch (type) {
            case "char": case "uchar": case "int8": case "uint8": return 1;
            case "short": case "ushort": case "int16": case "uint16": return 2;
            case "int": case "uint": case "float": case "int32": case "uint32": case "float32": return 4;
            case "double": case "float64": return 8;
            default: return -1;
        }
    }

    private static double get(ByteBuffer bb, int at, String type) {
        switch (type) {
            case "char": case "int8": return bb.get(at);
            case "uchar": case "uint8": return bb.get(at) & 0xff;
            case "short": case "int16": return bb.getShort(at);
            case "ushort": case "uint16": return bb.getShort(at) & 0xffff;
            case "int": case "int32": return bb.getInt(at);
            case "uint": case "uint32": return bb.getInt(at) & 0xffffffffL;
            case "float": case "float32": return bb.getFloat(at);
            case "double": case "float64": return bb.getDouble(at);
            default: return 0;
        }
    }

    /** Сетка из двоичного PLY (как пишет Scan3D). */
    static Mesh mesh(InputStream in) throws IOException {
        Head h = head(in);
        if (!h.format.equals("binary_little_endian")) throw new IOException("умею только двоичный PLY, а тут " + h.format);
        if (h.vertices <= 0 || h.faces <= 0) throw new IOException("в файле нет треугольников (это облако точек, не сетка)");
        int[] off = new int[h.vProps.size()];
        String[] type = new String[h.vProps.size()];
        int ix = -1, iy = -1, iz = -1, inx = -1, iny = -1, inz = -1, ir = -1, ig = -1, ib = -1, iq = -1, stride = 0;
        for (int i = 0; i < h.vProps.size(); i++) {
            String[] p = h.vProps.get(i).split(" ");
            type[i] = p[0];
            off[i] = stride;
            int sz = size(p[0]);
            if (sz < 0) throw new IOException("незнакомый тип " + p[0]);
            stride += sz;
            switch (p[1]) {
                case "x": ix = i; break;
                case "y": iy = i; break;
                case "z": iz = i; break;
                case "nx": inx = i; break;
                case "ny": iny = i; break;
                case "nz": inz = i; break;
                case "red": ir = i; break;
                case "green": ig = i; break;
                case "blue": ib = i; break;
                case "quality": iq = i; break;
                default: break;
            }
        }
        if (ix < 0 || iy < 0 || iz < 0) throw new IOException("у вершин нет x, y, z");
        int cs = size(h.faceCount), is = size(h.faceIndex);
        if (cs < 0 || is < 0) throw new IOException("незнакомый тип у треугольников");
        long need = (long) h.vertices * stride;
        if (need > 400L << 20) throw new IOException("модель слишком большая для просмотра");
        byte[] vb = readN(in, (int) need);
        ByteBuffer bb = ByteBuffer.wrap(vb).order(ByteOrder.LITTLE_ENDIAN);
        Mesh m = new Mesh();
        m.nv = h.vertices;
        m.v = new float[m.nv * 10];
        double[] lo = {1e30, 1e30, 1e30}, hi = {-1e30, -1e30, -1e30};
        for (int i = 0; i < m.nv; i++) {
            int a = i * stride, o = i * 10;
            double x = get(bb, a + off[ix], type[ix]), y = get(bb, a + off[iy], type[iy]), z = get(bb, a + off[iz], type[iz]);
            m.v[o] = (float) x;
            m.v[o + 1] = (float) y;
            m.v[o + 2] = (float) z;
            if (inx >= 0 && iny >= 0 && inz >= 0) {
                m.v[o + 3] = (float) get(bb, a + off[inx], type[inx]);
                m.v[o + 4] = (float) get(bb, a + off[iny], type[iny]);
                m.v[o + 5] = (float) get(bb, a + off[inz], type[inz]);
            } else {
                m.v[o + 5] = 1;
            }
            if (ir >= 0 && ig >= 0 && ib >= 0) {
                double k = type[ir].contains("char") || type[ir].contains("int8") ? 1 / 255.0 : 1;
                m.v[o + 6] = (float) (get(bb, a + off[ir], type[ir]) * k);
                m.v[o + 7] = (float) (get(bb, a + off[ig], type[ig]) * k);
                m.v[o + 8] = (float) (get(bb, a + off[ib], type[ib]) * k);
            } else {
                m.v[o + 6] = m.v[o + 7] = m.v[o + 8] = 0.8f;
            }
            m.v[o + 9] = iq >= 0 ? (float) get(bb, a + off[iq], type[iq]) : 6f;
            double[] p = {x, y, z};
            for (int k = 0; k < 3; k++) {
                lo[k] = Math.min(lo[k], p[k]);
                hi[k] = Math.max(hi[k], p[k]);
            }
        }
        vb = null;
        // треугольники: число углов (обычно 3), потом номера вершин; многоугольники режутся веером
        ArrayList<int[]> chunks = new ArrayList<>();
        int[] cur = new int[3 * 65536];
        int cn = 0, nf = 0;
        byte[] cb = new byte[cs], ibuf = new byte[is * 16];
        ByteBuffer ib1 = ByteBuffer.wrap(ibuf).order(ByteOrder.LITTLE_ENDIAN), cb1 = ByteBuffer.wrap(cb).order(ByteOrder.LITTLE_ENDIAN);
        java.io.BufferedInputStream bin = in instanceof java.io.BufferedInputStream ? (java.io.BufferedInputStream) in
                : new java.io.BufferedInputStream(in, 1 << 16);
        for (int i = 0; i < h.faces; i++) {
            readFully(bin, cb, cs);
            int k = (int) get(cb1, 0, h.faceCount);
            if (k < 3 || k > 16) throw new IOException("странный многоугольник: " + k + " углов");
            readFully(bin, ibuf, k * is);
            int a0 = (int) get(ib1, 0, h.faceIndex);
            for (int j = 1; j + 1 < k; j++) {
                if (cn + 3 > cur.length) {
                    chunks.add(cur);
                    cur = new int[cur.length];
                    cn = 0;
                }
                int a1 = (int) get(ib1, j * is, h.faceIndex), a2 = (int) get(ib1, (j + 1) * is, h.faceIndex);
                if (a0 < 0 || a1 < 0 || a2 < 0 || a0 >= m.nv || a1 >= m.nv || a2 >= m.nv) continue;
                cur[cn++] = a0;
                cur[cn++] = a1;
                cur[cn++] = a2;
                nf++;
            }
        }
        m.nf = nf;
        m.f = new int[nf * 3];
        int at = 0;
        for (int[] c : chunks) {
            System.arraycopy(c, 0, m.f, at, c.length);
            at += c.length;
        }
        System.arraycopy(cur, 0, m.f, at, cn);
        double side = Math.max(hi[0] - lo[0], Math.max(hi[1] - lo[1], hi[2] - lo[2]));
        double[] up = h.up != null ? h.up : new double[]{0, -1, 0};
        m.box = new double[]{(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2, Math.max(1e-3, side), up[0], up[1], up[2]};
        return m;
    }

    private static byte[] readN(InputStream in, int n) throws IOException {
        byte[] b = new byte[n];
        readFully(in, b, n);
        return b;
    }

    private static void readFully(InputStream in, byte[] b, int n) throws IOException {
        int off = 0;
        while (off < n) {
            int r = in.read(b, off, n - off);
            if (r < 0) throw new IOException("файл оборвался");
            off += r;
        }
    }

    /** «33 тыс. треугольников» */
    static String count(int n, String what) {
        if (n >= 1_000_000) return String.format(Locale.US, "%.1f млн %s", n / 1e6, what);
        if (n >= 1000) return String.format(Locale.US, "%.0f тыс. %s", n / 1e3, what);
        return n + " " + what;
    }
}
