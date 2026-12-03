// Проверка живой модели на компьютере: рисуем сцену (шар и кубик на полу с рисунком), камера обходит её,
// гироскоп считается из того же движения. Сравниваем найденную траекторию и сетку с правдой.
// Сборка: g++ -O2 -std=c++17 -pthread -Iapp/src/main/cpp tools/lf_synth.cpp app/src/main/cpp/lf_*.cpp -o /tmp/lf_synth
#include <cstdio>
#include <cstdlib>
#include <string>

#include "lf_engine.h"

using namespace lf;

static double hash3(int x, int y, int z) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)z * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return ((h ^ (h >> 16)) & 0xFFFFFF) / double(0xFFFFFF);
}
static double vnoise(const V3& p) {
    int x = (int)std::floor(p.x), y = (int)std::floor(p.y), z = (int)std::floor(p.z);
    double fx = p.x - x, fy = p.y - y, fz = p.z - z;
    auto s = [](double t) { return t * t * (3 - 2 * t); };
    double ux = s(fx), uy = s(fy), uz = s(fz);
    double r = 0;
    for (int c = 0; c < 8; c++) {
        int dx = c & 1, dy = (c >> 1) & 1, dz = (c >> 2) & 1;
        double w = (dx ? ux : 1 - ux) * (dy ? uy : 1 - uy) * (dz ? uz : 1 - uz);
        r += w * hash3(x + dx, y + dy, z + dz);
    }
    return r;
}
static V3 texture(const V3& p, int obj) {
    double n = 0.5 * vnoise(p * 60) + 0.3 * vnoise(p * 180 + V3(7, 3, 1)) + 0.2 * vnoise(p * 500 + V3(1, 9, 4));
    V3 base = obj == 0 ? V3(0.9, 0.5, 0.3) : obj == 1 ? V3(0.3, 0.6, 0.9) : V3(0.6, 0.65, 0.5);
    double k = 0.25 + 0.95 * n;
    return base * k;
}

struct Scene {
    V3 S{0, 0, 0};
    double r = 0.07;
    V3 Bc{0.12, -0.03, 0.03};
    double bh = 0.04;
    double ground = -0.07;
    // ближайшее пересечение луча; возвращает расстояние вдоль луча и цвет
    bool hit(const V3& o, const V3& d, double& t, V3& col) const {
        t = 1e9;
        int obj = -1;
        V3 n;
        {   // шар
            V3 oc = o - S;
            double b = dot(oc, d), c = dot(oc, oc) - r * r, disc = b * b - c;
            if (disc > 0) {
                double tt = -b - std::sqrt(disc);
                if (tt > 1e-4 && tt < t) { t = tt; obj = 0; n = normalized(o + d * tt - S); }
            }
        }
        {   // кубик
            double tmin = -1e9, tmax = 1e9;
            int ax = -1;
            for (int a = 0; a < 3; a++) {
                double oa = o[a], da = d[a], lo = Bc[a] - bh, hi = Bc[a] + bh;
                if (std::fabs(da) < 1e-12) { if (oa < lo || oa > hi) { tmin = 1e9; break; } continue; }
                double t1 = (lo - oa) / da, t2 = (hi - oa) / da;
                if (t1 > t2) std::swap(t1, t2);
                if (t1 > tmin) { tmin = t1; ax = a; }
                tmax = std::min(tmax, t2);
            }
            if (tmin < tmax && tmin > 1e-4 && tmin < t) {
                t = tmin; obj = 1;
                double v[3] = {0, 0, 0};
                v[ax] = d[ax] > 0 ? -1 : 1;
                n = V3(v[0], v[1], v[2]);
            }
        }
        if (d.y < -1e-9) { // пол
            double tt = (ground - o.y) / d.y;
            if (tt > 1e-4 && tt < t) { t = tt; obj = 2; n = V3(0, 1, 0); }
        }
        if (obj < 0) { // далёкий фон с рисунком
            col = texture(d * 3.0, 2) * 0.6;
            t = 1e9;
            return false;
        }
        V3 p = o + d * t;
        V3 L = normalized(V3(0.3, 1, 0.4));
        double sh = 0.45 + 0.55 * std::max(0.0, dot(n, L));
        col = texture(p, obj) * sh;
        return true;
    }
};

struct Traj {
    V3 L{0.03, -0.02, 0.01};
    double R = 0.33, H = 0.13, w0 = 25.0 * M_PI / 180;
    Traj() { if (const char* e = std::getenv("LF_SPEED")) w0 = atof(e) * M_PI / 180; }
    void at(double t, V3& C, M3& Rwc) const {
        double a = w0 * t + 0.6 * std::sin(0.7 * t) * 0.05;
        double hh = H + 0.01 * std::sin(1.3 * t);
        C = L + V3(R * std::sin(a), hh, -R * std::cos(a));
        V3 z = normalized(L - C);
        // дрожь руки
        V3 jit(0.004 * std::sin(11 * t), 0.004 * std::sin(7.3 * t + 1), 0.003 * std::sin(5.1 * t + 2));
        z = normalized(z + jit);
        V3 down(0, -1, 0);
        V3 x = normalized(down - z * dot(down, z));
        double roll = 0.03 * std::sin(1.7 * t);
        V3 y = cross(z, x);
        x = normalized(x * std::cos(roll) + y * std::sin(roll));
        y = cross(z, x);
        Rwc = M3::rows(x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z);
    }
};

int main(int argc, char** argv) {
    double T = argc > 1 ? atof(argv[1]) : 8.0;
    double focusErr = argc > 2 ? atof(argv[2]) : 0.0;
    const int W = 640, Hh = 480;
    const double fx = 464.6, cx = 319.5, cy = 239.5;
    Scene sc;
    Traj tj;
    const M3 Pcd = M3::rows(0, -1, 0, -1, 0, 0, 0, 0, -1); // матрица 90°
    V3 C0;
    M3 R0;
    tj.at(0, C0, R0);
    double tf;
    V3 colc;
    sc.hit(C0, R0 * V3(0, 0, 1), tf, colc);
    Config cfg;
    cfg.w = W; cfg.h = Hh; cfg.fx = fx; cfg.fy = fx; cfg.cx = cx; cfg.cy = cy;
    cfg.focusM = tf * (1 + focusErr);
    cfg.sensorOrientation = 90;
    cfg.workDir = std::getenv("LF_DIR") ? std::getenv("LF_DIR") : "/tmp/lf_test";
    cfg.sync = !(argc > 3 && std::string(argv[3]) == "async");
    cfg.threads = 4;
    std::system(("rm -rf " + cfg.workDir).c_str());
    cfg.anchors = std::getenv("LF_ANCHORS") != nullptr;
    Engine eng(cfg);
    M3 Rcw0 = R0.t();
    V3 up_d = Pcd.t() * (Rcw0 * V3(0, 1, 0));
    eng.setUp(up_d.x, up_d.y, up_d.z);
    std::printf("фокус (правда) %.3f м, задано %.3f м\n", tf, cfg.focusM);

    // ошибка модели во времени: шар и пол, медиана отклонения вершин, мм
    const V3 SphC0 = Rcw0 * (sc.S - C0);
    const V3 nGr = Rcw0 * V3(0, 1, 0);
    const double dGr = dot(nGr, Rcw0 * (V3(0, sc.ground, 0) - C0));
    auto medErr = [&](const std::vector<V3>& verts, double s, double& es, double& eg, int& ns, int& ng) {
        std::vector<double> a, b;
        for (const V3& v : verts) {
            V3 p = v * s;
            double ds = norm(p - SphC0);
            if (ds < sc.r * 1.15) a.push_back(std::fabs(ds - sc.r));
            else if (std::fabs(dot(nGr, p) - dGr) < 0.03 && ds > 0.1) b.push_back(std::fabs(dot(nGr, p) - dGr));
        }
        auto med = [](std::vector<double> v) { if (v.empty()) return -1.0; std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
        es = med(a); eg = med(b); ns = (int)a.size(); ng = (int)b.size();
    };
    std::vector<uint8_t> Y(W * Hh), U(W * Hh / 4), Vv(W * Hh / 4);
    int meshKnown = 0;
    // снимки-якоря: раз в секунду «снимок», раз в 4 с — «расчёт по снимкам» (правда в чужой системе + шум)
    const bool useAnchors = std::getenv("LF_ANCHORS") != nullptr;
    Sim3 Ssf;
    Ssf.s = 2.3;
    Ssf.R = expSO3(V3(0.4, -0.2, 0.9));
    Ssf.t = V3(1, 2, 3);
    std::vector<std::pair<int, double>> shotsT;
    Rng anoise(11);
    auto sendAnchors = [&]() {
        std::vector<int> ids;
        std::vector<double> R9, C3;
        for (auto& st : shotsT) {
            V3 C;
            M3 Rwc;
            tj.at(st.second, C, Rwc);
            M3 Rcw = expSO3(V3(anoise.uni() - 0.5, anoise.uni() - 0.5, anoise.uni() - 0.5) * 0.0035) * Rwc.t() * Ssf.R.t();
            V3 Cs = Ssf.apply(C) + V3(anoise.uni() - 0.5, anoise.uni() - 0.5, anoise.uni() - 0.5) * (0.001 * Ssf.s);
            ids.push_back(st.first);
            for (int q = 0; q < 9; q++) R9.push_back(Rcw.m[q]);
            C3.push_back(Cs.x); C3.push_back(Cs.y); C3.push_back(Cs.z);
        }
        eng.setAnchorPoses(ids, R9, C3);
    };
    std::vector<std::pair<double, std::vector<V3>>> snaps;
    Rng noise(7);
    const double noiseAmp = std::getenv("LF_NOISE") ? atof(std::getenv("LF_NOISE")) : 3.0;
    int nf = (int)(T * 30);
    int gyroIdx = 0;
    std::vector<std::pair<double, V3>> gtC;
    double msSum = 0;
    for (int k = 0; k < nf; k++) {
        double t = k / 30.0;
        // гироскоп до этого кадра (+20 мс вперёд, как на телефоне)
        while (gyroIdx / 400.0 <= t + 0.02) {
            double tg = gyroIdx / 400.0, h = 0.0005;
            V3 Ca, Cb;
            M3 Ra, Rb;
            tj.at(tg - h, Ca, Ra);
            tj.at(tg + h, Cb, Rb);
            V3 wc = logSO3(Ra.t() * Rb) / (2 * h);
            V3 wd = Pcd.t() * wc;
            wd = wd + V3(noise.uni() - 0.5, noise.uni() - 0.5, noise.uni() - 0.5) * 0.006;
            eng.gyro((int64_t)(tg * 1e9), (float)wd.x, (float)wd.y, (float)wd.z);
            gyroIdx++;
        }
        V3 C;
        M3 Rwc;
        tj.at(t, C, Rwc);
        gtC.emplace_back(t, C);
        for (int y = 0; y < Hh; y++)
            for (int x = 0; x < W; x++) {
                V3 acc;
                for (int s = 0; s < 4; s++) {
                    double sx = x + (s & 1 ? 0.25 : -0.25), sy = y + (s & 2 ? 0.25 : -0.25);
                    V3 d = normalized(Rwc * V3((sx - cx) / fx, (sy - cy) / fx, 1));
                    double tt;
                    V3 col;
                    sc.hit(C, d, tt, col);
                    acc += col;
                }
                acc = acc * 0.25;
                double yy = 255 * (0.299 * acc.x + 0.587 * acc.y + 0.114 * acc.z) + (noise.uni() - 0.5) * noiseAmp;
                Y[y * W + x] = (uint8_t)std::max(0.0, std::min(255.0, yy));
                if ((x & 1) == 0 && (y & 1) == 0) {
                    double r = 255 * acc.x, g = 255 * acc.y, b = 255 * acc.z, l = 0.299 * r + 0.587 * g + 0.114 * b;
                    U[(y / 2) * (W / 2) + x / 2] = (uint8_t)std::max(0.0, std::min(255.0, 128 + (b - l) / 1.772));
                    Vv[(y / 2) * (W / 2) + x / 2] = (uint8_t)std::max(0.0, std::min(255.0, 128 + (r - l) / 1.402));
                }
            }
        auto a = std::chrono::steady_clock::now();
        eng.frame((int64_t)(t * 1e9), Y.data(), W, U.data(), Vv.data(), W / 2, 1);
        msSum += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
        if (useAnchors && k % 30 == 15) {
            int id = (int)shotsT.size() + 1;
            shotsT.emplace_back(id, t);
            eng.anchorPhoto(id, (int64_t)(t * 1e9));
        }
        if (useAnchors && k % 120 == 119 && shotsT.size() >= 3) sendAnchors();
        if (k % 60 == 59) {
            std::vector<float> mv;
            std::vector<uint32_t> mf;
            meshKnown = eng.meshCopy(-1, mv, mf);
            int stride = std::getenv("LF_STRIDE") ? atoi(std::getenv("LF_STRIDE")) : 10;
            std::vector<V3> verts;
            for (size_t q = 0; q + 2 < mv.size(); q += stride) verts.emplace_back(mv[q], mv[q + 1], mv[q + 2]);
            snaps.emplace_back(t, verts);
        }
        if (k % 30 == 0 && std::getenv("LF_VERBOSE")) {
            Status s = eng.status();
            std::printf("t=%.1f с: состояние %d, точек %d (карты %d), ключевых %d, глубин %d, вершин %d\n", t, s.state, s.tracks,
                        s.mapTracks, s.kfs, s.depthMaps, s.verts);
        }
    }
    if (useAnchors && shotsT.size() >= 3) sendAnchors();
    std::string sum = eng.finish();
    std::printf("ИТОГ: %s\nсреднее время на кадр (вместе с глубиной, 1 поток вызова): %.1f мс\n", sum.c_str(), msSum / nf);

    // траектория: сравнить центры камер в системе первой камеры
    FILE* fp = std::fopen((cfg.workDir + "/trajectory.csv").c_str(), "r");
    char line[1024];
    std::fgets(line, sizeof line, fp);
    double se = 0, scaleNum = 0, scaleDen = 0;
    int n = 0;
    std::vector<std::pair<V3, V3>> pairs;
    while (std::fgets(line, sizeof line, fp)) {
        long long tn;
        double c[3];
        if (std::sscanf(line, "%lld,%lf,%lf,%lf", &tn, &c[0], &c[1], &c[2]) != 4) continue;
        double t = tn * 1e-9;
        V3 Cg;
        M3 Rg;
        tj.at(t, Cg, Rg);
        V3 g = Rcw0 * (Cg - C0);
        V3 e(c[0], c[1], c[2]);
        pairs.emplace_back(e, g);
        scaleNum += dot(e, g);
        scaleDen += dot(e, e);
    }
    std::fclose(fp);
    double sbest = scaleDen > 0 ? scaleNum / scaleDen : 1;
    double se2 = 0;
    for (auto& p : pairs) {
        se += dot(p.first - p.second, p.first - p.second);
        V3 d = p.first * sbest - p.second;
        se2 += dot(d, d);
        n++;
    }
    // масштаб слежения по времени: длина пути по слежению / по правде, окнами по 2 с
    if (std::getenv("LF_SCALET")) {
        std::printf("масштаб слежения по времени (путь слежения / путь правды):");
        size_t i0 = 0;
        for (size_t i = 1; i < pairs.size(); i++) {
            if (i - i0 < 60 && i + 1 < pairs.size()) continue;
            double le = 0, lg = 0;
            for (size_t j = i0 + 1; j <= i; j++) { le += norm(pairs[j].first - pairs[j - 1].first); lg += norm(pairs[j].second - pairs[j - 1].second); }
            std::printf(" %.3f", lg > 1e-6 ? le / lg : 0.0);
            i0 = i;
        }
        std::printf("\n");
    }
    std::printf("траектория: положений %d, ошибка %.1f мм (после подгонки масштаба ×%.3f — %.1f мм)\n", n,
                n ? 1000 * std::sqrt(se / n) : -1.0, sbest, n ? 1000 * std::sqrt(se2 / n) : -1.0);

    // Форма независимо от системы координат: совместить модель с правдой по поверхностям (подобие, 12 шагов
    // «ближайшая точка на шаре/кубе/полу»), затем медиана отклонения и масштаб совмещения.
    const M3 Rwc0 = Rcw0.t();
    auto closestGT = [&](const V3& p, V3& q) -> double {
        double best = 1e9;
        V3 d = p - sc.S;
        double ds = norm(d);
        if (ds > 1e-9) { V3 c = sc.S + d * (sc.r / ds); double e = norm(p - c); if (e < best) { best = e; q = c; } }
        V3 g(p.x, sc.ground, p.z);
        { double e = norm(p - g); if (e < best) { best = e; q = g; } }
        V3 lo = sc.Bc - V3(sc.bh, sc.bh, sc.bh), hi = sc.Bc + V3(sc.bh, sc.bh, sc.bh);
        V3 c(std::max(lo.x, std::min(hi.x, p.x)), std::max(lo.y, std::min(hi.y, p.y)), std::max(lo.z, std::min(hi.z, p.z)));
        if (norm(c - p) < 1e-12) { // внутри — на ближайшую грань
            double dd[6] = {p.x - lo.x, hi.x - p.x, p.y - lo.y, hi.y - p.y, p.z - lo.z, hi.z - p.z};
            int k = (int)(std::min_element(dd, dd + 6) - dd);
            if (k == 0) c.x = lo.x; else if (k == 1) c.x = hi.x; else if (k == 2) c.y = lo.y; else if (k == 3) c.y = hi.y; else if (k == 4) c.z = lo.z; else c.z = hi.z;
        }
        { double e = norm(p - c); if (e < best) { best = e; q = c; } }
        return best;
    };
    auto shapeErr = [&](const std::vector<V3>& vc0, double& med, double& scale) {
        std::vector<V3> P;
        for (size_t i = 0; i < vc0.size(); i += std::max<size_t>(1, vc0.size() / 6000)) P.push_back(Rwc0 * vc0[i] + C0);
        Sim3 T;
        for (int it = 0; it < 12; it++) {
            std::vector<V3> a, b;
            for (const V3& p : P) { V3 q, tp = T.apply(p); if (closestGT(tp, q) < 0.03) { a.push_back(tp); b.push_back(q); } }
            Sim3 d;
            if (!fitSim3(a, b, d)) break;
            T.R = d.R * T.R; T.t = d.R * T.t * d.s + d.t; T.s *= d.s;
        }
        std::vector<double> e;
        for (const V3& p : P) { V3 q; double v = closestGT(T.apply(p), q); if (v < 0.03) e.push_back(v); }
        med = e.empty() ? -1 : medianOf(e);
        scale = T.s;
    };
    // модель во времени — после подгонки масштаба (видна форма, а не общий масштаб от фокуса)
    for (auto& sn : snaps) {
        double es, eg;
        int ns, ng;
        medErr(sn.second, sbest, es, eg, ns, ng);
        double sm, sca;
        shapeErr(sn.second, sm, sca);
        std::printf("  модель на %4.1f с: форма %.2f мм (масштаб ×%.3f) | шар %.2f мм, пол %.2f мм в исходной системе\n", sn.first,
                    sm * 1000, sca, es * 1000, eg * 1000);
    }
    // сетка: расстояние вершин до поверхности шара и пола
    FILE* mp = std::fopen((cfg.workDir + "/live_model.ply").c_str(), "rb");
    if (!mp) { std::printf("сетки нет\n"); return 1; }
    int nv = 0, nfc = 0;
    while (std::fgets(line, sizeof line, mp)) {
        std::sscanf(line, "element vertex %d", &nv);
        std::sscanf(line, "element face %d", &nfc);
        if (std::string(line).find("end_header") == 0) break;
    }
    V3 Sc0 = Rcw0 * (sc.S - C0);
    V3 nG = Rcw0 * V3(0, 1, 0);
    double dG = dot(nG, Rcw0 * (V3(0, sc.ground, 0) - C0));
    std::vector<V3> verts;
    for (int i = 0; i < nv; i++) {
        float v[6], q;
        uint8_t c[3];
        if (std::fread(v, 4, 6, mp) != 6 || std::fread(c, 1, 3, mp) != 3 || std::fread(&q, 4, 1, mp) != 1) break;
        verts.emplace_back(v[0], v[1], v[2]);
    }
    std::fclose(mp);
    auto pct = [](std::vector<double> v, double q) { if (v.empty()) return -1.0; std::sort(v.begin(), v.end()); return v[(size_t)(q * (v.size() - 1))]; };
    std::printf("сетка: вершин %d, треугольников %d\n", nv, nfc);
    for (int pass = 0; pass < 2; pass++) {
        double s = pass == 0 ? 1.0 : sbest; // второй проход: масштаб подогнан по траектории — остаётся ошибка формы
        std::vector<double> es, eg;
        for (const V3& v : verts) {
            V3 p = v * s;
            double ds = norm(p - Sc0);
            if (ds < sc.r * 1.4) es.push_back(std::fabs(ds - sc.r));
            else if (std::fabs(dot(nG, p) - dG) < 0.03 && norm(p - Sc0) > 0.1) eg.push_back(std::fabs(dot(nG, p) - dG));
        }
        std::printf(" %s\n  шар: вершин %d, отклонение медиана %.1f мм, 90%% %.1f мм\n", pass == 0 ? "как есть:" : "после подгонки масштаба:",
                    (int)es.size(), 1000 * pct(es, 0.5), 1000 * pct(es, 0.9));
        std::printf("  пол: вершин %d, отклонение медиана %.1f мм, 90%% %.1f мм\n", (int)eg.size(), 1000 * pct(eg, 0.5), 1000 * pct(eg, 0.9));
    }
    return 0;
}
