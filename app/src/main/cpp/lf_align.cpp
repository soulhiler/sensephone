#include "lf_align.h"

#include "lf_image.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace lf {

FILE* g_alignDump = nullptr;   // для разбора на компьютере: пары первого шага (точка, точка модели, направление, ошибка)

namespace {

// «Фотография» модели лучами: для каждого пикселя уменьшенной картинки — первая поверхность модели
// (переход знака расстояния с + на −) и её направление (наклон расстояния).
struct ModelView {
    Cam K;
    Pose P;  // мир модели → камера (твёрдое, без масштаба)
    std::vector<V3> V, N;
    std::vector<uint8_t> ok;
};

void raycast(const Volume& vol, const ModelView& in, float minW, ModelView& mv, int threads) {
    const Cam& K = in.K;
    mv.K = K;
    mv.P = in.P;
    const int w = K.w, h = K.h;
    mv.V.assign((size_t)w * h, V3());
    mv.N.assign((size_t)w * h, V3());
    mv.ok.assign((size_t)w * h, 0);
    const M3 Rwc = in.P.R.t();
    const V3 C = in.P.center();
    // куб, внутри которого есть значения (sample требует соседей)
    const V3 lo = vol.org + V3(vol.vox, vol.vox, vol.vox) * 1.01;
    const V3 hi = vol.org + V3(vol.vox, vol.vox, vol.vox) * (vol.N - 1.01);
    const double tr = vol.trunc, vx = vol.vox;
    parallelFor(h, threads, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++)
            for (int x = 0; x < w; x++) {
                V3 d = Rwc * K.ray(x, y);
                d = d / norm(d);
                // пересечение луча с кубом
                double tn = 0.02, tf = 1e9;
                const double o[3] = {C.x, C.y, C.z}, dd[3] = {d.x, d.y, d.z}, l[3] = {lo.x, lo.y, lo.z}, u[3] = {hi.x, hi.y, hi.z};
                bool miss = false;
                for (int a = 0; a < 3; a++) {
                    if (std::fabs(dd[a]) < 1e-12) {
                        if (o[a] < l[a] || o[a] > u[a]) miss = true;
                        continue;
                    }
                    double t1 = (l[a] - o[a]) / dd[a], t2 = (u[a] - o[a]) / dd[a];
                    if (t1 > t2) std::swap(t1, t2);
                    tn = std::max(tn, t1);
                    tf = std::min(tf, t2);
                }
                if (miss || tn >= tf) continue;
                double t = tn, tp = 0;
                float fp = 0;
                bool prev = false;
                V3 g;
                while (t < tf) {
                    float f;
                    V3 p = C + d * t;
                    if (!vol.sample(p, f, g, minW)) {
                        prev = false;
                        t += vx;
                        continue;
                    }
                    if (prev && fp > 0 && f < 0) {
                        double th = tp + (t - tp) * fp / (fp - f);
                        V3 q = C + d * th;
                        float fq;
                        V3 gq;
                        if (!vol.sample(q, fq, gq, minW)) gq = g;
                        double gn = norm(gq);
                        if (gn > 1e-9 && dot(gq, d) < 0) {
                            size_t i = (size_t)y * w + x;
                            mv.V[i] = q;
                            mv.N[i] = gq / gn;
                            mv.ok[i] = 1;
                        }
                        break;
                    }
                    tp = t;
                    fp = f;
                    prev = true;
                    t += f > 0 ? std::max(0.5 * vx, 0.8 * f * tr) : 0.5 * vx;
                }
            }
    });
}

// Убрать из «фотографии» модели точки у скачков глубины (края предметов): пара у края часто берёт не ту
// поверхность — точку стола за краем ящика сравнивают с боком ящика.
void dropModelEdges(ModelView& mv, double rel) {
    const int w = mv.K.w, h = mv.K.h;
    std::vector<double> z((size_t)w * h, 0);
    for (int i = 0; i < w * h; i++) if (mv.ok[i]) z[i] = mv.P.toCam(mv.V[i]).z;
    std::vector<uint8_t> ok2 = mv.ok;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            size_t i = (size_t)y * w + x;
            if (!mv.ok[i]) continue;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    int xx = x + dx, yy = y + dy;
                    if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
                    size_t j = (size_t)yy * w + xx;
                    if (!mv.ok[j] || std::fabs(z[j] - z[i]) > rel * z[i]) { ok2[i] = 0; dy = 2; break; }
                }
        }
    mv.ok.swap(ok2);
}

// Убрать точки модели, где её поверхность круто поворачивает (рёбра и углы): объём скругляет выпуклые рёбра
// внутрь, и острое ребро новой карты оказывается «снаружи» модели — подгонка сжимает карту без причины.
void dropModelCurved(ModelView& mv, double maxDeg) {
    const int w = mv.K.w, h = mv.K.h;
    const double cmin = std::cos(maxDeg * M_PI / 180);
    std::vector<uint8_t> ok2 = mv.ok;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            size_t i = (size_t)y * w + x;
            if (!mv.ok[i]) continue;
            bool bad = false;
            for (int dy = -1; dy <= 1 && !bad; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    int xx = x + dx, yy = y + dy;
                    if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
                    size_t j = (size_t)yy * w + xx;
                    if (mv.ok[j] && dot(mv.N[i], mv.N[j]) < cmin) { bad = true; break; }
                }
            if (bad) ok2[i] = 0;
        }
    mv.ok.swap(ok2);
}

// Сумма по парам: H, g для шага поправки; возвращает число пар и сумму r².
// Шаг: поворот около середины карты c, сдвиг, масштаб — около точки sp (середина карты или камера).
int accumulate(const std::vector<V3>& pts, const std::vector<V3>& nrm, double ncos, const Sim3& S, const ModelView& mv, const V3& c,
               const V3& cam, double maxDist, double hub, double H[49], double g[7], double& r2) {
    int n = 0;
    r2 = 0;
    const int w = mv.K.w, h = mv.K.h;
    const bool useN = ncos > -1.5 && nrm.size() == pts.size();
    for (size_t k = 0; k < pts.size(); k++) {
        const V3& p = pts[k];
        V3 q = S.apply(p);
        V3 Xc = mv.P.toCam(q);
        if (Xc.z <= 0.02) continue;
        int u = (int)std::lround(mv.K.fx * Xc.x / Xc.z + mv.K.cx), v = (int)std::lround(mv.K.fy * Xc.y / Xc.z + mv.K.cy);
        if (u < 0 || v < 0 || u >= w || v >= h) continue;
        size_t i = (size_t)v * w + u;
        if (!mv.ok[i]) continue;
        V3 dq = q - mv.V[i];
        if (norm(dq) > maxDist) continue;
        const V3& N = mv.N[i];
        // пара только если поверхности смотрят в одну сторону: иначе точка края предмета «садится» на пол за ним
        if (useN && dot(S.R * nrm[k], N) < ncos) continue;
        double r = dot(N, dq);
        if (g_alignDump && H)
            std::fprintf(g_alignDump, "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%d,%d,%.5f,%.5f,%.5f\n", q.x, q.y, q.z, mv.V[i].x,
                         mv.V[i].y, mv.V[i].z, N.x, N.y, N.z, r, u, v, c.x, c.y, c.z);
        r2 += r * r;
        n++;
        if (!H) continue;
        double wt = std::fabs(r) < hub ? 1.0 : hub / std::fabs(r);
        V3 jr = cross(q - c, N);
        double J[7] = {jr.x, jr.y, jr.z, N.x, N.y, N.z, dot(N, q - cam)};
        for (int k = 0; k < 7; k++) {
            g[k] += wt * J[k] * r;
            for (int m = 0; m <= k; m++) H[k * 7 + m] += wt * J[k] * J[m];
        }
    }
    if (H)
        for (int k = 0; k < 7; k++)
            for (int m = k + 1; m < 7; m++) H[k * 7 + m] = H[m * 7 + k];
    return n;
}

bool solve7(const double H[49], const double g[7], double d[7]) {
    double L[49] = {0};
    for (int i = 0; i < 7; i++)
        for (int j = 0; j <= i; j++) {
            double s = H[i * 7 + j];
            for (int k = 0; k < j; k++) s -= L[i * 7 + k] * L[j * 7 + k];
            if (i == j) {
                if (s <= 0) return false;
                L[i * 7 + i] = std::sqrt(s);
            } else L[i * 7 + j] = s / L[j * 7 + j];
        }
    double y[7];
    for (int i = 0; i < 7; i++) {
        double s = -g[i];
        for (int k = 0; k < i; k++) s -= L[i * 7 + k] * y[k];
        y[i] = s / L[i * 7 + i];
    }
    for (int i = 6; i >= 0; i--) {
        double s = y[i];
        for (int k = i + 1; k < 7; k++) s -= L[k * 7 + i] * d[k];
        d[i] = s / L[i * 7 + i];
    }
    return true;
}

} // namespace

void alignParamsFromEnv(AlignParams& p) {
    auto envd = [](const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; };
    p.sigRotDeg = envd("LF_SIGROT", p.sigRotDeg);
    p.sigMove = envd("LF_SIGMOVE", p.sigMove);
    p.sigScale = envd("LF_SIGSCALE", p.sigScale);
    p.maxRotDeg = envd("LF_MAXROT", p.maxRotDeg);
    p.maxMove = envd("LF_MAXMOVE", p.maxMove);
    p.maxScale = envd("LF_MAXSCALE", p.maxScale);
    p.minOverlap = envd("LF_MINOV", p.minOverlap);
    p.maxDist[0] = envd("LF_MD0", p.maxDist[0]);
    p.minW = (float)envd("LF_MINW", p.minW);
    if (std::getenv("LF_MINW") && !std::getenv("LF_MINWREL")) p.minWRel = 0;
    p.minWRel = envd("LF_MINWREL", p.minWRel);
    p.drift = envd("LF_ALPHA", p.drift);
    p.normalCos = envd("LF_NCOS", p.normalCos);
    p.scaleFrom = (int)envd("LF_SCALEFROM", p.scaleFrom);
    p.modelEdge = envd("LF_MEDGE", p.modelEdge);
    p.mapEdge = envd("LF_EDGE", p.mapEdge);
    p.modelCurvDeg = envd("LF_CURV", p.modelCurvDeg);
    p.minSolvePairs = (int)envd("LF_MINSOLVE", p.minSolvePairs);
    p.maxDist[1] = envd("LF_MD1", p.maxDist[1]);
    p.maxDist[2] = envd("LF_MD2", p.maxDist[2]);
}

bool alignProjective(const Volume& vol, const ImgF& depth, const Cam& K, const Pose& P, Sim3& T, const AlignParams& prm,
                     AlignStats& st, int threads) {
    st = AlignStats();
    if (!vol.ready) { st.why = "нет модели"; return false; }
    // точки карты в системе слежения
    std::vector<V3> pts, nrm;
    const M3 Rwc = P.R.t();
    V3 pc;
    const bool wantN = prm.normalCos > -1.5;
    const double mapEdge = prm.mapEdge;   // точки карты у скачка глубины (край предмета) — мимо
    const int nb = 3;   // соседи для направления поверхности карты — через 3 точки (по соседним шумно)
    for (int y = 1; y < depth.h - 1; y += prm.stride)
        for (int x = 1; x < depth.w - 1; x += prm.stride) {
            float z = depth.at(x, y);
            if (z <= 0) continue;
            V3 n;
            if (wantN) {
                if (x < nb || y < nb || x >= depth.w - nb || y >= depth.h - nb) continue;
                float zr = depth.at(x + nb, y), zl = depth.at(x - nb, y), zd = depth.at(x, y + nb), zu = depth.at(x, y - nb);
                if (zr <= 0 || zl <= 0 || zd <= 0 || zu <= 0) continue;   // у края карты — направление не определить
                V3 dx = K.ray(x + nb, y) * zr - K.ray(x - nb, y) * zl, dy = K.ray(x, y + nb) * zd - K.ray(x, y - nb) * zu;
                n = cross(dx, dy);
                double nl = norm(n);
                if (nl < 1e-12) continue;
                n = n / nl;
                if (dot(n, K.ray(x, y)) > 0) n = n * -1.0;   // к камере
                n = Rwc * n;
            }
            if (mapEdge > 0) {
                bool edge = false;
                for (int dy = -2; dy <= 2 && !edge; dy += 2)
                    for (int dx = -2; dx <= 2 && !edge; dx += 2) {
                        int xx = x + dx, yy = y + dy;
                        if (xx < 0 || yy < 0 || xx >= depth.w || yy >= depth.h) { edge = true; break; }
                        float zn = depth.at(xx, yy);
                        if (zn <= 0 || std::fabs(zn - z) > mapEdge * z) edge = true;
                    }
                if (edge) continue;
            }
            V3 p = Rwc * (K.ray(x, y) * z - P.t);
            pts.push_back(p);
            if (wantN) nrm.push_back(n);
            pc += p;
        }
    st.pts = (int)pts.size();
    if (st.pts < prm.minPairs) { st.why = "мало точек в карте"; return false; }
    pc = pc / (double)pts.size();
    st.pc = pc;
    // снимок модели из того места, где камера по нынешней поправке
    ModelView want, mv;
    Cam Kd = K;
    Kd.w = depth.w;
    Kd.h = depth.h;
    want.K = Kd.scaled(1.0 / prm.rayStride);
    want.P = T.mapPose(P);
    raycast(vol, want, prm.minW, mv, threads);
    if (prm.modelEdge > 0) dropModelEdges(mv, prm.modelEdge);
    if (prm.modelCurvDeg > 0) dropModelCurved(mv, prm.modelCurvDeg);
    const V3 c = T.apply(pc);         // поворот — около середины карты
    // Масштаб — около середины карты. Проверено на настоящей съёмке: около камеры масштаб путается со сдвигом
    // вдоль взгляда (плоскость, снятая прямо, одинаково сдвигается и растягивается), приложилось вдвое меньше карт.
    const V3 cam = c;
    // шаг (поворот около c, масштаб около cam, сдвиг) как подобие
    auto stepSim3 = [&](const V3& th, const V3& dt, double ls) {
        Sim3 D;
        D.R = expSO3(th);
        D.s = std::exp(ls);
        D.t = D.R * (cam - c) + c + dt - D.R * cam * D.s;
        return D;
    };
    // до: пары на грубой и точной ступенях
    double r2;
    // видит ли карта построенное — по всем парам (без проверки направлений: она только для подгонки)
    st.pairs0 = accumulate(pts, nrm, -2, T, mv, c, cam, prm.maxDist[0], 1, nullptr, nullptr, r2);
    int nf0 = accumulate(pts, nrm, -2, T, mv, c, cam, prm.maxDist[2], 1, nullptr, nullptr, r2);
    st.rms0 = nf0 ? std::sqrt(r2 / nf0) : 1e9;
    if (st.pairs0 < prm.minPairs || st.pairs0 < prm.minOverlap * st.pts) {
        st.why = "карта почти не видит построенного";
        st.pairs = nf0;
        st.rms1 = st.rms0;
        return false;
    }
    Sim3 S = T;
    const double sn2 = 0.003 * 0.003; // шум точки, м²
    const double sig[7] = {prm.sigRotDeg * M_PI / 180, prm.sigRotDeg * M_PI / 180, prm.sigRotDeg * M_PI / 180,
                           prm.sigMove, prm.sigMove, prm.sigMove, prm.sigScale};
    for (int lev = 0; lev < 3; lev++) {
        static const double hubK = std::getenv("LF_HUBK") ? std::atof(std::getenv("LF_HUBK")) : 0.3;
        const double md = prm.maxDist[lev], hub = std::max(0.004, hubK * md);
        for (int it = 0; it < prm.iters[lev]; it++) {
            double H[49] = {0}, g[7] = {0};
            int n = accumulate(pts, nrm, prm.normalCos, S, mv, c, cam, md, hub, H, g, r2);
            if (g_alignDump) { std::fclose(g_alignDump); g_alignDump = nullptr; }
            if (n < prm.minSolvePairs) break;
            // мягкая привязка накопленного шага к нулю (держит то, что картой не определяется: сдвиг вдоль плоскости)
            Sim3 D = compose(S, inverse(T));
            V3 dl = logSO3(D.R);
            // сдвиг в том же разложении: D(c) = R(cam−c)+c+dt − R·cam·s + R·c·s → dt = D(c) − c − R(cam−c) + R(cam−c)s
            V3 dtr = D.apply(c) - c - D.R * (cam - c) * (1 - D.s);
            double cur[7] = {dl.x, dl.y, dl.z, dtr.x, dtr.y, dtr.z, std::log(D.s)};
            for (int a = 0; a < 7; a++) {
                double wa = sn2 / (sig[a] * sig[a]);
                H[a * 8] += wa;
                g[a] += wa * cur[a];
            }
            double tracev = 0;
            for (int a = 0; a < 7; a++) tracev += H[a * 8];
            for (int a = 0; a < 7; a++) H[a * 8] += 1e-6 * tracev + 1e-12;
            double d[7];
            if (!solve7(H, g, d)) break;
            Sim3 Dl = stepSim3(V3(d[0], d[1], d[2]), V3(d[3], d[4], d[5]), d[6]);
            S = compose(Dl, S);
            S.R = orthonormalize(S.R);
            if (std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) < 1e-5 && std::sqrt(d[3] * d[3] + d[4] * d[4] + d[5] * d[5]) < 2e-5 &&
                std::fabs(d[6]) < 1e-5)
                break;
        }
    }
    int nfS = accumulate(pts, nrm, prm.normalCos, S, mv, c, cam, prm.maxDist[2], 1, nullptr, nullptr, r2);
    (void)nfS;
    st.pairs = accumulate(pts, nrm, -2, S, mv, c, cam, prm.maxDist[2], 1, nullptr, nullptr, r2);
    st.rms1 = st.pairs ? std::sqrt(r2 / st.pairs) : 1e9;
    st.moveMm = norm(S.apply(pc) - T.apply(pc)) * 1000;
    st.rotDeg = angleOf(S.R * T.R.t()) * 180 / M_PI;
    st.scale = S.s / T.s;
    if (st.pairs < prm.minPairs || st.pairs < prm.minOverlap * st.pts) { st.why = "мало пар после"; return false; }
    if (st.rms1 > st.rms0 * 1.02) { st.why = "не стало лучше"; return false; }
    if (st.moveMm > prm.maxMove * 1000 || st.rotDeg > prm.maxRotDeg || std::fabs(std::log(st.scale)) > std::log(1 + prm.maxScale)) {
        st.why = "слишком большой скачок";
        return false;
    }
    T = S;
    st.why = "";
    return true;
}

} // namespace lf
