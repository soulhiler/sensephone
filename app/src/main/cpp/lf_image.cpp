#include "lf_image.h"

#include <algorithm>
#include <cmath>

namespace lf {

void downsample2(const ImgF& src, ImgF& dst) {
    int W = src.w / 2, H = src.h / 2;
    dst.alloc(W, H);
    for (int y = 0; y < H; y++) {
        const float* a = src.row(2 * y);
        const float* b = src.row(2 * y + 1);
        float* o = dst.row(y);
        for (int x = 0; x < W; x++) o[x] = 0.25f * (a[2 * x] + a[2 * x + 1] + b[2 * x] + b[2 * x + 1]);
    }
}

void gradients(const ImgF& im, ImgF& gx, ImgF& gy) {
    gx.alloc(im.w, im.h);
    gy.alloc(im.w, im.h);
    for (int y = 1; y < im.h - 1; y++) {
        const float* p = im.row(y);
        const float* u = im.row(y - 1);
        const float* d = im.row(y + 1);
        float* ox = gx.row(y);
        float* oy = gy.row(y);
        for (int x = 1; x < im.w - 1; x++) {
            // Шарр: точнее простой разности, меньше ошибка направления
            ox[x] = (3.f * (u[x + 1] - u[x - 1]) + 10.f * (p[x + 1] - p[x - 1]) + 3.f * (d[x + 1] - d[x - 1])) / 32.f;
            oy[x] = (3.f * (d[x - 1] - u[x - 1]) + 10.f * (d[x] - u[x]) + 3.f * (d[x + 1] - u[x + 1])) / 32.f;
        }
    }
}

void boxSum(const float* in, float* out, int w, int h, int r, std::vector<float>& tmp) {
    tmp.resize((size_t)w * h);
    for (int y = 0; y < h; y++) {
        const float* p = in + (size_t)y * w;
        float* t = &tmp[(size_t)y * w];
        float s = 0;
        for (int x = 0; x <= std::min(r, w - 1); x++) s += p[x];
        for (int x = 0; x < w; x++) {
            t[x] = s;
            int add = x + r + 1, sub = x - r;
            if (add < w) s += p[add];
            if (sub >= 0) s -= p[sub];
        }
    }
    std::vector<float> col(h);
    for (int x = 0; x < w; x++) {
        float s = 0;
        for (int y = 0; y <= std::min(r, h - 1); y++) s += tmp[(size_t)y * w + x];
        for (int y = 0; y < h; y++) {
            out[(size_t)y * w + x] = s;
            int add = y + r + 1, sub = y - r;
            if (add < h) s += tmp[(size_t)add * w + x];
            if (sub >= 0) s -= tmp[(size_t)sub * w + x];
        }
    }
}

void boxSum3(const float* a, const float* b, const float* c, float* oa, float* ob, float* oc, int w, int h, int r,
             std::vector<float>& tmp) {
    const size_t N = (size_t)w * h;
    tmp.resize(N * 3);
    float* ta = tmp.data();
    float* tb = ta + N;
    float* tc = tb + N;
    for (int y = 0; y < h; y++) {
        const size_t o = (size_t)y * w;
        float sa = 0, sb = 0, sc = 0;
        for (int x = 0; x <= std::min(r, w - 1); x++) { sa += a[o + x]; sb += b[o + x]; sc += c[o + x]; }
        for (int x = 0; x < w; x++) {
            ta[o + x] = sa; tb[o + x] = sb; tc[o + x] = sc;
            int add = x + r + 1, sub = x - r;
            if (add < w) { sa += a[o + add]; sb += b[o + add]; sc += c[o + add]; }
            if (sub >= 0) { sa -= a[o + sub]; sb -= b[o + sub]; sc -= c[o + sub]; }
        }
    }
    // по столбцам — построчно, чтобы читать память подряд
    std::vector<float> ra(w, 0.f), rb(w, 0.f), rc(w, 0.f);
    for (int y = 0; y <= std::min(r, h - 1); y++) {
        const size_t o = (size_t)y * w;
        for (int x = 0; x < w; x++) { ra[x] += ta[o + x]; rb[x] += tb[o + x]; rc[x] += tc[o + x]; }
    }
    for (int y = 0; y < h; y++) {
        const size_t o = (size_t)y * w;
        for (int x = 0; x < w; x++) { oa[o + x] = ra[x]; ob[o + x] = rb[x]; oc[o + x] = rc[x]; }
        int add = y + r + 1, sub = y - r;
        if (add < h) {
            const size_t q = (size_t)add * w;
            for (int x = 0; x < w; x++) { ra[x] += ta[q + x]; rb[x] += tb[q + x]; rc[x] += tc[q + x]; }
        }
        if (sub >= 0) {
            const size_t q = (size_t)sub * w;
            for (int x = 0; x < w; x++) { ra[x] -= ta[q + x]; rb[x] -= tb[q + x]; rc[x] -= tc[q + x]; }
        }
    }
}

void Pyr::build(const ImgF& base, int levels) {
    n = std::min(levels, 5);
    lv[0] = base;
    for (int i = 1; i < n; i++) downsample2(lv[i - 1], lv[i]);
    for (int i = 0; i < n; i++) gradients(lv[i], gx[i], gy[i]);
}

void klt(const Pyr& A, const Pyr& B, const std::vector<P2>& pa, std::vector<P2>& pb, std::vector<uint8_t>& ok,
         int half, int iters) {
    const int n = (int)pa.size();
    ok.assign(n, 0);
    const int win = 2 * half + 1, np = win * win;
    std::vector<float> T(np), GX(np), GY(np);
    const int L0 = std::min(A.n, B.n) - 1;
    for (int i = 0; i < n; i++) {
        float sc = 1.f / (float)(1 << L0);
        float dx = (pb[i].x - pa[i].x) * sc, dy = (pb[i].y - pa[i].y) * sc;
        bool good = true, tmplOk = false;
        for (int L = L0; L >= 0; --L) {
            const ImgF& IA = A.lv[L];
            const ImgF& IB = B.lv[L];
            float s = 1.f / (float)(1 << L);
            float px = (pa[i].x + 0.5f) * s - 0.5f, py = (pa[i].y + 0.5f) * s - 0.5f;
            if (!insideB(IA, px, py, (float)half + 1)) {
                if (L == 0) { good = false; break; }
                dx *= 2; dy *= 2;
                continue;
            }
            double hxx = 0, hxy = 0, hyy = 0;
            int k = 0;
            for (int yy = -half; yy <= half; yy++)
                for (int xx = -half; xx <= half; xx++, k++) {
                    float x = px + xx, y = py + yy;
                    T[k] = bilinear(IA, x, y);
                    GX[k] = bilinear(A.gx[L], x, y);
                    GY[k] = bilinear(A.gy[L], x, y);
                    hxx += GX[k] * GX[k];
                    hxy += GX[k] * GY[k];
                    hyy += GY[k] * GY[k];
                }
            double det = hxx * hyy - hxy * hxy, tr = hxx + hyy;
            double minEig = 0.5 * (tr - std::sqrt(std::max(0.0, tr * tr - 4 * det))) / np;
            if (minEig < 0.3 || det <= 1e-9) {
                if (L == 0) { good = false; break; }
                dx *= 2; dy *= 2;
                continue;
            }
            tmplOk = (L == 0);
            double ixx = hyy / det, ixy = -hxy / det, iyy = hxx / det;
            for (int it = 0; it < iters; it++) {
                float qx = px + dx, qy = py + dy;
                if (!insideB(IB, qx, qy, (float)half + 1)) { good = false; break; }
                double bx = 0, by = 0;
                k = 0;
                for (int yy = -half; yy <= half; yy++)
                    for (int xx = -half; xx <= half; xx++, k++) {
                        float e = T[k] - bilinear(IB, qx + xx, qy + yy);
                        bx += e * GX[k];
                        by += e * GY[k];
                    }
                double ux = ixx * bx + ixy * by, uy = ixy * bx + iyy * by;
                dx += (float)ux;
                dy += (float)uy;
                if (ux * ux + uy * uy < 1e-4) break;
            }
            if (!good) break;
            if (L > 0) { dx *= 2; dy *= 2; }
        }
        if (good && tmplOk) {
            // проверка похожести: средняя разница яркости в окне
            const ImgF& IB = B.lv[0];
            float qx = pa[i].x + dx, qy = pa[i].y + dy;
            if (!insideB(IB, qx, qy, (float)half + 1)) good = false;
            else {
                double e = 0;
                int k = 0;
                for (int yy = -half; yy <= half; yy++)
                    for (int xx = -half; xx <= half; xx++, k++) e += std::fabs(T[k] - bilinear(IB, qx + xx, qy + yy));
                if (e / np > 22) good = false;
            }
        } else good = false;
        pb[i] = P2(pa[i].x + dx, pa[i].y + dy);
        ok[i] = good ? 1 : 0;
    }
}

void detectCorners(const ImgF& im, const ImgF& gx, const ImgF& gy, const std::vector<P2>& existing, int maxNew,
                   std::vector<P2>& out, int cell, int border, float minDist) {
    out.clear();
    if (maxNew <= 0) return;
    const int w = im.w, h = im.h;
    std::vector<float> xx((size_t)w * h), yy((size_t)w * h), xy((size_t)w * h), tmp;
    for (size_t i = 0; i < xx.size(); i++) {
        float a = gx.d[i], b = gy.d[i];
        xx[i] = a * a;
        yy[i] = b * b;
        xy[i] = a * b;
    }
    std::vector<float> sxx(xx.size()), syy(xx.size()), sxy(xx.size());
    boxSum(xx.data(), sxx.data(), w, h, 2, tmp);
    boxSum(yy.data(), syy.data(), w, h, 2, tmp);
    boxSum(xy.data(), sxy.data(), w, h, 2, tmp);
    // занятость: клетки 4×4 пкс
    const int ow = (w + 3) / 4, oh = (h + 3) / 4;
    std::vector<uint8_t> occ((size_t)ow * oh, 0);
    auto mark = [&](float px, float py) {
        int r = (int)std::ceil(minDist / 4);
        int cx = (int)(px / 4), cy = (int)(py / 4);
        for (int y = std::max(0, cy - r); y <= std::min(oh - 1, cy + r); y++)
            for (int x = std::max(0, cx - r); x <= std::min(ow - 1, cx + r); x++)
                if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r) occ[(size_t)y * ow + x] = 1;
    };
    for (const P2& p : existing) mark(p.x, p.y);
    struct C { float r; int x, y; };
    std::vector<C> cand;
    float gmax = 0;
    for (int cy0 = border; cy0 < h - border; cy0 += cell)
        for (int cx0 = border; cx0 < w - border; cx0 += cell) {
            C best{0, -1, -1};
            for (int y = cy0; y < std::min(cy0 + cell, h - border); y++)
                for (int x = cx0; x < std::min(cx0 + cell, w - border); x++) {
                    if (occ[(size_t)(y / 4) * ow + x / 4]) continue;
                    size_t i = (size_t)y * w + x;
                    float a = sxx[i], b = syy[i], c = sxy[i];
                    float r = 0.5f * (a + b) - std::sqrt(0.25f * (a - b) * (a - b) + c * c);
                    if (r > best.r) best = {r, x, y};
                }
            if (best.x >= 0) {
                cand.push_back(best);
                gmax = std::max(gmax, best.r);
            }
        }
    std::sort(cand.begin(), cand.end(), [](const C& a, const C& b) { return a.r > b.r; });
    const float thr = std::max(60.f, 0.004f * gmax);
    for (const C& c : cand) {
        if ((int)out.size() >= maxNew || c.r < thr) break;
        if (occ[(size_t)(c.y / 4) * ow + c.x / 4]) continue;
        out.emplace_back((float)c.x, (float)c.y);
        mark((float)c.x, (float)c.y);
    }
}

void parallelFor(int n, int threads, const std::function<void(int, int)>& body) {
    threads = std::max(1, std::min(threads, n));
    if (threads == 1) { body(0, n); return; }
    std::vector<std::thread> th;
    int chunk = (n + threads - 1) / threads;
    for (int t = 0; t < threads; t++) {
        int a = t * chunk, b = std::min(n, a + chunk);
        if (a >= b) break;
        th.emplace_back([&body, a, b] { body(a, b); });
    }
    for (auto& t : th) t.join();
}

} // namespace lf
