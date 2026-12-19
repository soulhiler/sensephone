// Уточнение модели после съёмки — см. lf_refine.h.
#include "lf_refine.h"

#include <deque>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <vector>

#include "lf_dense.h"
#include "lf_math.h"

namespace lf {
namespace {

struct RKF {
    int id = 0;
    long long tns = 0;
    Cam K;
    Pose Pt;                 // по слежению (мир слежения → камера)
    double med = 0, dmin = 0, dmax = 0, blur = 0;
    bool sfm = false;
    M3 Rs;                   // по снимкам: мир расчёта → камера
    V3 Cs;                   // по снимкам: центр камеры
    double k = 1;            // во сколько раз единица слежения здесь больше единицы старта
    Pose P;                  // итог: система и масштаб слежения на старте
    bool fused = false;
};

double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::vector<double> nums(const std::string& line) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string tok;
    while (std::getline(ss, tok, ',')) v.push_back(std::atof(tok.c_str()));
    return v;
}

bool readPpm(const std::string& fn, std::vector<uint8_t>& rgb, int& w, int& h) {
    FILE* f = std::fopen(fn.c_str(), "rb");
    if (!f) return false;
    char m[3] = {0};
    int mx;
    if (std::fscanf(f, "%2s %d %d %d", m, &w, &h, &mx) != 4 || std::strcmp(m, "P6") != 0) { std::fclose(f); return false; }
    std::fgetc(f);
    rgb.resize((size_t)w * h * 3);
    bool ok = std::fread(rgb.data(), 1, rgb.size(), f) == rgb.size();
    std::fclose(f);
    return ok;
}

std::shared_ptr<const ImgF> toGray(const std::vector<uint8_t>& rgb, int w, int h) {
    auto g = std::make_shared<ImgF>();
    g->alloc(w, h);
    for (int i = 0; i < w * h; i++) g->d[i] = 0.299f * rgb[i * 3] + 0.587f * rgb[i * 3 + 1] + 0.114f * rgb[i * 3 + 2];
    return g;
}

// Подобие B ≈ s·R·A + t по парам точек (Хорн: кватернион — собственный вектор 4×4)
bool similarity(const std::vector<V3>& A, const std::vector<V3>& B, double& s, M3& R, V3& t) {
    const size_t n = A.size();
    if (n < 3 || B.size() != n) return false;
    V3 ma, mb;
    for (size_t i = 0; i < n; i++) { ma += A[i]; mb += B[i]; }
    ma = ma / (double)n;
    mb = mb / (double)n;
    double S[3][3] = {{0}}, aa = 0;
    for (size_t i = 0; i < n; i++) {
        const V3 a = A[i] - ma, b = B[i] - mb;
        const double av[3] = {a.x, a.y, a.z}, bv[3] = {b.x, b.y, b.z};
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) S[r][c] += av[r] * bv[c];
        aa += dot(a, a);
    }
    if (aa < 1e-18) return false;
    const double Sxx = S[0][0], Sxy = S[0][1], Sxz = S[0][2], Syx = S[1][0], Syy = S[1][1], Syz = S[1][2], Szx = S[2][0],
                 Szy = S[2][1], Szz = S[2][2];
    double N[16] = {Sxx + Syy + Szz, Syz - Szy,        Szx - Sxz,        Sxy - Syx,
                    Syz - Szy,       Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz,
                    Szx - Sxz,       Sxy + Syx,        -Sxx + Syy - Szz, Syz + Szy,
                    Sxy - Syx,       Szx + Sxz,        Syz + Szy,        -Sxx - Syy + Szz};
    double w[4], V[16];
    jacobiEigen(4, N, w, V);
    double qw = V[0 * 4 + 3], qx = V[1 * 4 + 3], qy = V[2 * 4 + 3], qz = V[3 * 4 + 3];
    const double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= qn; qx /= qn; qy /= qn; qz /= qn;
    R = M3::rows(1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
                 2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
                 2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy));
    double ab = 0;
    for (size_t i = 0; i < n; i++) ab += dot(B[i] - mb, R * (A[i] - ma));
    s = ab / aa;
    t = mb - R * ma * s;
    return s > 0;
}

} // namespace

std::string refineScan(const RefineIn& in, bool* okOut) {
    if (okOut) *okOut = false;
    const double t0 = nowMs();
    char buf[512];
    std::string rep;
    // ---- кадры: калибровка и положения слежения
    std::vector<RKF> kfs;
    std::map<int, int> byId;
    {
        std::ifstream csv(in.kfDir + "/keyframes.csv");
        std::string line;
        if (!std::getline(csv, line)) return "уточнение: нет keyframes.csv";
        while (std::getline(csv, line)) {
            std::vector<double> v = nums(line);
            if (v.size() < 18) continue;
            RKF k;
            k.id = (int)v[0];
            k.tns = std::atoll(line.substr(line.find(',') + 1).c_str());
            k.K.fx = v[2]; k.K.fy = v[3]; k.K.cx = v[4]; k.K.cy = v[5];
            for (int q = 0; q < 9; q++) k.Pt.R.m[q] = v[6 + q];
            k.Pt.t = V3(v[15], v[16], v[17]);
            byId[k.id] = (int)kfs.size();
            kfs.push_back(k);
        }
    }
    // ---- журнал: глубина кадра, диапазон перебора, смаз, объём, верх
    V3 volC;
    double volSide = 0, vox = 0;
    V3 up(in.up[0], in.up[1], in.up[2]);
    {
        std::ifstream lg(in.logPath);
        std::string line;
        int lastDepth = -1;
        while (std::getline(lg, line)) {
            int id = 0, n = 0;
            float a = 0;
            double x, y, z, s, v;
            const char* c = line.c_str();
            while (*c == ' ') c++;
            if (std::sscanf(c, "ключевой %d:", &id) == 1) {
                size_t p = line.rfind("глубина ");
                auto it = byId.find(id);
                if (p != std::string::npos && it != byId.end()) kfs[it->second].med = std::atof(line.c_str() + p + std::strlen("глубина "));
            } else if (std::sscanf(c, "глубина кадра %d: опор %d, диапазон %f", &id, &n, &a) == 3) {
                size_t p = line.find("–", line.find("диапазон"));
                auto it = byId.find(id);
                lastDepth = -1;
                if (p != std::string::npos && it != byId.end()) {
                    kfs[it->second].dmin = a;
                    kfs[it->second].dmax = std::atof(line.c_str() + p + std::strlen("–"));
                    lastDepth = it->second;
                }
            } else if (lastDepth >= 0 && std::strncmp(c, "вес взгляда", std::strlen("вес взгляда")) == 0) {
                size_t p = line.find("смаз ");
                if (p != std::string::npos) kfs[lastDepth].blur = std::atof(line.c_str() + p + std::strlen("смаз "));
                lastDepth = -1;
            } else if (std::sscanf(c, "объём: центр (%lf %lf %lf), сторона %lf м, ячейка %lf мм", &x, &y, &z, &s, &v) == 5) {
                volC = V3(x, y, z);
                volSide = s;
                vox = v / 1000;
            } else if (norm(up) < 0.5 && std::sscanf(c, "верх мира: %lf %lf %lf", &x, &y, &z) == 3) {
                up = V3(x, y, z);
            }
        }
    }
    if (volSide <= 0 || vox <= 0) return "уточнение: в журнале нет объёма";
    // ---- положения по снимкам
    int nS = 0;
    {
        std::ifstream pc(in.posesCsv);
        std::string line;
        while (std::getline(pc, line)) {
            std::vector<double> v = nums(line);
            if (v.size() < 13) continue;
            auto it = byId.find((int)v[0]);
            if (it == byId.end()) continue;
            RKF& k = kfs[it->second];
            for (int q = 0; q < 9; q++) k.Rs.m[q] = v[1 + q];
            k.Cs = V3(v[10], v[11], v[12]);
            k.sfm = true;
            nS++;
        }
    }
    std::vector<int> reg;   // сошедшиеся кадры по времени
    for (size_t i = 0; i < kfs.size(); i++) if (kfs[i].sfm) reg.push_back((int)i);
    std::sort(reg.begin(), reg.end(), [&](int a, int b) { return kfs[a].tns < kfs[b].tns; });
    std::snprintf(buf, sizeof buf, "уточнение: кадров %d, по снимкам сошлось %d", (int)kfs.size(), (int)reg.size());
    rep += buf;
    // кадров в расчёт могли дать не все (длинная съёмка — каждый k-й), поэтому порог — по числу, а долю проверяет вызывающий
    if ((int)reg.size() < 20) return rep + " — мало, модель не уточняю";
    // ---- в систему и масштаб слежения на старте: подобие по первым кадрам (там слежение точнее всего)
    const int n0 = std::max(10, (int)reg.size() / 12);
    std::vector<V3> A, B;
    for (int q = 0; q < n0; q++) { A.push_back(kfs[reg[q]].Cs); B.push_back(kfs[reg[q]].Pt.center()); }
    double s0;
    M3 R0;
    V3 tr0;
    if (!similarity(A, B, s0, R0, tr0)) return rep + "; подобие к слежению не найдено";
    double fit = 0;
    for (int q = 0; q < n0; q++) fit += dot(R0 * A[q] * s0 + tr0 - B[q], R0 * A[q] * s0 + tr0 - B[q]);
    fit = std::sqrt(fit / n0);
    std::vector<V3> Cm(reg.size()), Ct(reg.size());
    std::vector<double> tt(reg.size());
    for (size_t q = 0; q < reg.size(); q++) {
        RKF& k = kfs[reg[q]];
        Cm[q] = R0 * k.Cs * s0 + tr0;
        Ct[q] = k.Pt.center();
        tt[q] = (k.tns - kfs[reg[0]].tns) * 1e-9;
        k.P.R = k.Rs * R0.t();
        k.P.t = -(k.P.R * Cm[q]);
    }
    // масштаб слежения к старту вдоль съёмки: отношение длин отрезков пути, сглаженное по времени (±2 с)
    struct Seg { double t, r, w; };
    std::vector<Seg> segs;
    for (size_t a = 0; a < reg.size(); a++)
        for (size_t b = a + 1; b < std::min(reg.size(), a + 6); b++) {
            const double lt = norm(Ct[b] - Ct[a]), lm = norm(Cm[b] - Cm[a]);
            if (lm > 0.008) segs.push_back({(tt[a] + tt[b]) / 2, lt / lm, lm * lm});
        }
    for (size_t q = 0; q < reg.size(); q++) {
        double sw = 0, sr = 0;
        for (const Seg& g : segs) {
            const double w = g.w * std::exp(-0.5 * (g.t - tt[q]) * (g.t - tt[q]) / 4.0);
            sw += w;
            sr += w * g.r;
        }
        kfs[reg[q]].k = sw > 1e-12 ? sr / sw : 1.0;
    }
    {
        const RKF& e = kfs[reg.back()];
        std::snprintf(buf, sizeof buf, "; к старту ×%.4f (по %d кадрам, расхождение %.1f мм); слежение к концу ×%.3f, повёрнуто на %.1f°", s0, n0,
                      fit * 1000, e.k, angleOf(e.Pt.R.t() * e.P.R) * 180 / M_PI);
        rep += buf;
    }
    // ---- глубина заново и модель заново
    std::map<int, std::shared_ptr<const ImgF>> gray;
    std::map<int, std::vector<uint8_t>> rgbs;
    int imgW = 0, imgH = 0;
    auto load = [&](int i) -> bool {
        if (gray.count(i)) return (bool)gray[i];
        std::vector<uint8_t> rgb;
        int w, h;
        char fn[600];
        std::snprintf(fn, sizeof fn, "%s/kf_%04d.ppm", in.kfDir.c_str(), kfs[i].id);
        if (!readPpm(fn, rgb, w, h)) { gray[i] = nullptr; return false; }
        imgW = w;
        imgH = h;
        gray[i] = toGray(rgb, w, h);
        rgbs[i] = std::move(rgb);
        return true;
    };
    DenseParams prm;
    prm.threads = in.threads;
    // глубина кадра reg[q] с положениями по кадрам: опоры и диапазон — как в движке
    auto depthFor = [&](size_t q, ImgF& depth, ImgF& conf, DenseStats& ds, double& med) -> bool {
        RKF& k = kfs[reg[q]];
        if (!load(reg[q])) return false;
        k.K.w = imgW;
        k.K.h = imgH;
        med = k.med > 0 ? k.med / k.k : std::max(0.03, k.P.toCam(volC).z);
        float dmin = (float)(k.dmin / k.k), dmax = (float)(k.dmax / k.k);
        if (k.dmax <= 0) {   // диапазона нет в журнале — по кубу живой съёмки, как в движке
            dmin = 1e9f;
            dmax = 0;
            for (int c = 0; c < 8; c++) {
                V3 X = volC + V3((c & 1) ? 0.5 : -0.5, (c & 2) ? 0.5 : -0.5, (c & 4) ? 0.5 : -0.5) * volSide;
                float z = (float)k.P.toCam(X).z;
                dmin = std::min(dmin, z);
                dmax = std::max(dmax, z);
            }
            dmin = std::max({dmin, (float)(0.3 * med), 0.03f});
            dmax = std::min(dmax, (float)(4 * med));
        }
        if (dmax <= dmin * 1.1f) return false;
        // опоры — как в движке: прошлые кадры с базой около 10% глубины, взгляд почти тот же
        const V3 Ck = k.P.center();
        const V3 zk = k.P.R.t() * V3(0, 0, 1);
        struct Cnd { double score; int i; };
        std::vector<Cnd> cnd;
        for (size_t p = 0; p < q; p++) {
            const RKF& o = kfs[reg[p]];
            if (o.id < k.id - 40) continue;
            const double ratio = norm(Ck - o.P.center()) / std::max(1e-6, med);
            const double ang = std::acos(std::max(-1.0, std::min(1.0, dot(zk, o.P.R.t() * V3(0, 0, 1))))) * 180 / M_PI;
            if (ratio >= 0.03 && ratio <= 0.3 && ang < 35) cnd.push_back({std::fabs(ratio - 0.10), reg[p]});
        }
        std::sort(cnd.begin(), cnd.end(), [](const Cnd& a, const Cnd& b) { return a.score < b.score; });
        std::vector<int> pick;
        if (!cnd.empty()) {
            pick.push_back(cnd[0].i);
            for (size_t c = 1; c < cnd.size(); c++)
                if (norm(kfs[cnd[c].i].P.center() - kfs[cnd[0].i].P.center()) > 0.03 * med) { pick.push_back(cnd[c].i); break; }
        }
        std::vector<DepthView> sv;
        for (int p : pick)
            if (load(p)) {
                DepthView d;
                d.gray = gray[p];
                d.K = kfs[p].K;
                d.K.w = imgW;
                d.K.h = imgH;
                d.P = kfs[p].P;
                sv.push_back(d);
            }
        if (sv.empty()) return false;
        std::vector<const DepthView*> src;
        for (auto& d : sv) src.push_back(&d);
        DepthView ref;
        ref.gray = gray[reg[q]];
        ref.K = k.K;
        ref.P = k.P;
        return computeDepth(ref, src, dmin, dmax, prm, depth, conf, ds) && ds.valid > 200;
    };
    // ---- куб модели. Живой куб ставится в начале съёмки по первому взгляду; на стуле 03.12 он стоял мимо
    // (в нём 4% точек стула). Если в живом кубе меньше трети ближних точек — куб переносится туда, куда смотрели
    // камеры (точка, ближайшая ко всем осям взгляда), и растёт до 2,5 расстояний до камер (не больше двух живых).
    V3 cubeC = volC;
    double cubeSide = volSide;
    {
        double A[9] = {0}, b[3] = {0};
        std::vector<double> dist;
        for (int i : reg) {
            const V3 C = kfs[i].P.center(), d = kfs[i].P.R.t() * V3(0, 0, 1);
            const double dv[3] = {d.x, d.y, d.z}, cv[3] = {C.x, C.y, C.z};
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++) {
                    const double M = (r == c ? 1.0 : 0.0) - dv[r] * dv[c];
                    A[r * 3 + c] += M;
                    b[r] += M * cv[c];
                }
        }
        double w[3], V[9];
        jacobiEigen(3, A, w, V);   // по возрастанию
        if (w[0] > 0.05 * w[2]) {
            double L[3] = {0, 0, 0};
            for (int e = 0; e < 3; e++) {
                const double proj = (V[0 * 3 + e] * b[0] + V[1 * 3 + e] * b[1] + V[2 * 3 + e] * b[2]) / w[e];
                for (int r = 0; r < 3; r++) L[r] += V[r * 3 + e] * proj;
            }
            const V3 Lp(L[0], L[1], L[2]);
            for (int i : reg) dist.push_back(norm(kfs[i].P.center() - Lp));
            std::nth_element(dist.begin(), dist.begin() + dist.size() / 2, dist.end());
            const double dm = dist[dist.size() / 2];
            // ближние точки глубины (до 2,5 расстояний до камер от точки взгляда) — по каждому 6-му кадру
            long nearN = 0, inLive = 0;
            for (size_t q = 0; q < reg.size(); q += 6) {
                if (in.cancel && in.cancel->load()) break;
                ImgF depth, conf;
                DenseStats ds;
                double med;
                if (!depthFor(q, depth, conf, ds, med)) continue;
                const RKF& k = kfs[reg[q]];
                for (int y = 0; y < depth.h; y += 3)
                    for (int x = 0; x < depth.w; x += 3) {
                        const float z = depth.at(x, y);
                        if (z <= 0) continue;
                        const V3 X = k.P.R.t() * (k.K.ray(x, y) * z - k.P.t);
                        if (norm(X - Lp) > 2.5 * dm) continue;
                        nearN++;
                        const V3 r = X - volC;
                        if (std::fabs(r.x) <= volSide / 2 && std::fabs(r.y) <= volSide / 2 && std::fabs(r.z) <= volSide / 2) inLive++;
                    }
            }
            gray.clear();
            rgbs.clear();
            const double frac = nearN ? (double)inLive / nearN : 1.0;
            if (nearN > 1000 && frac < 0.33) {
                cubeC = Lp;
                cubeSide = std::min(2 * volSide, std::max(volSide, 2.5 * dm));
                std::snprintf(buf, sizeof buf, "; куб перенесён туда, куда смотрели камеры (в живом было %.0f%% ближних точек): центр (%.3f %.3f %.3f), сторона %.3f",
                              100 * frac, cubeC.x, cubeC.y, cubeC.z, cubeSide);
            } else {
                std::snprintf(buf, sizeof buf, "; куб — живой (в нём %.0f%% ближних точек)", 100 * frac);
            }
            rep += buf;
        }
    }
    Volume vol;
    {
        const int n = std::min(160, std::max(16, (int)std::lround(cubeSide / vox)));   // ячейка — как вживую, но не больше 160³
        vol.init(cubeC, cubeSide, n);
    }
    int fused = 0, tried = 0;
    double msDepth = 0, msFuse = 0, wSum = 0, validSum = 0;
    long long wN = 0;
    // Фильтр согласия карт перед вплавлением (с 0.27; приём из FeedForward, check_support, docs/hypotheses.md Г-13):
    // карта ждёт, пока посчитаются 8 следующих, и сверяется с соседями с обеих сторон. Допуск мягче, чем вживую
    // (3% против 1,5%): карты по снимкам и так точнее, и при 1,5% на коробке пропадает заметная часть стенок, а на
    // миске — покрытие у эталонных точек (ближе 2 мм 81% → 77%); при 3% — 80%, наружный край чище. LF_SUPPORT=0 — без.
    const float supTol = std::getenv("LF_SUPPORT") ? (float)std::atof(std::getenv("LF_SUPPORT")) : 0.03f;
    static const int kOffs[] = {-8, -6, -4, -2, -1, 1, 2, 4, 6, 8};
    const int kAhead = 8, kBehind = 8;
    struct Win {
        size_t q = 0;
        ImgF depth, conf;
        double med = 0;
        double validFrac = 0;
        std::vector<uint8_t> rgb;
    };
    std::deque<Win> win;          // посчитанные карты: до kBehind уже вплавленных, текущая и до kAhead ждущих
    size_t nextFuse = 0;          // номер в win первой ещё не вплавленной
    long long supPts = 0, supKept = 0;
    auto fuseAt = [&](size_t wi) {
        Win& it = win[wi];
        RKF& k = kfs[reg[it.q]];
        double ta = nowMs();
        ImgF depthF;
        if (supTol > 0) {
            std::vector<SupportMap> nb;
            for (int o : kOffs) {
                const long j = (long)wi + o;
                if (j < 0 || j >= (long)win.size()) continue;
                const RKF& kj = kfs[reg[win[j].q]];
                Cam Kj = kj.K;
                Kj.w = win[j].depth.w;
                Kj.h = win[j].depth.h;
                nb.push_back({&win[j].depth, Kj, kj.P});
            }
            Cam Kd = k.K;
            Kd.w = it.depth.w;
            Kd.h = it.depth.h;
            SupportStats sst;
            supportFilter(it.depth, Kd, k.P, nb, supTol, 2, depthF, sst, in.threads);
            supPts += sst.points;
            supKept += sst.kept;
        } else {
            depthF = it.depth;
        }
        // вес взгляда — как в движке: уверенность совпадения × прямота взгляда × близость × резкость
        const float wBlur = 1.f / (1.f + (float)(k.blur * k.blur) / 2.25f);
        ImgF wimg;
        wimg.alloc(depthF.w, depthF.h);
        const Cam& K = k.K;
        for (int y = 1; y < depthF.h - 1; y++)
            for (int x = 1; x < depthF.w - 1; x++) {
                const float z = depthF.at(x, y);
                if (z <= 0) continue;
                // наклон поверхности — по исходной карте (фильтр мог вырезать соседей точки)
                const float zr = it.depth.at(x + 1, y), zl = it.depth.at(x - 1, y), zd = it.depth.at(x, y + 1), zu = it.depth.at(x, y - 1);
                const V3 c = K.ray(x, y) * z;
                const V3 dx = zr > 0 ? K.ray(x + 1, y) * zr - c : (zl > 0 ? c - K.ray(x - 1, y) * zl : V3());
                const V3 dy = zd > 0 ? K.ray(x, y + 1) * zd - c : (zu > 0 ? c - K.ray(x, y - 1) * zu : V3());
                const V3 n = cross(dx, dy);
                const double nn = norm(n);
                const float cosA = nn > 1e-12 ? (float)std::fabs(dot(n, c) / (nn * norm(c))) : 0.5f;
                const float wAng = std::max(0.f, std::min(1.f, (cosA - 0.15f) / 0.85f));
                const float rel = (float)(it.med / z);
                const float wv = it.conf.at(x, y) * wAng * std::min(2.f, rel * rel) * wBlur;
                wimg.d[(size_t)y * depthF.w + x] = wv;
                if (wv > 0) { wSum += wv; wN++; }
            }
        validSum += it.validFrac;
        vol.integrate(depthF, wimg, K, k.P, it.rgb, K, in.threads);
        msFuse += nowMs() - ta;
        k.fused = true;
        fused++;
    };
    // вплавить всё, у чего уже посчитаны соседи впереди (или впереди больше ничего не будет)
    auto fuseReady = [&](bool all) {
        while (nextFuse < win.size() && (all || win.size() - 1 - nextFuse >= (size_t)kAhead)) {
            fuseAt(nextFuse);
            nextFuse++;
            while (nextFuse > (size_t)kBehind) {   // старые соседи больше не нужны
                win.pop_front();
                nextFuse--;
            }
        }
    };
    for (size_t q = 0; q < reg.size(); q++) {
        RKF& k = kfs[reg[q]];
        if (in.cancel && in.cancel->load()) {
            std::snprintf(buf, sizeof buf, "; прервано на %d из %d кадров — модель не уточнена", (int)q, (int)reg.size());
            return rep + buf;
        }
        if (in.progress) in.progress((int)q, (int)reg.size());
        // кадры, которые как опоры больше не понадобятся, — из памяти
        for (auto it = gray.begin(); it != gray.end();) {
            if (kfs[it->first].id < k.id - 45) { rgbs.erase(it->first); it = gray.erase(it); } else ++it;
        }
        ImgF depth, conf;
        DenseStats ds;
        double med = 0;
        tried++;
        double ta = nowMs();
        const bool ok = depthFor(q, depth, conf, ds, med);
        msDepth += nowMs() - ta;
        if (!ok) continue;
        if (const char* dd = std::getenv("LF_REFINE_DUMP")) {   // разбор вне телефона: карты глубины и положения, как сшивались
            char fn[600];
            std::snprintf(fn, sizeof fn, "%s/d_%04d.pgm", dd, k.id);
            if (FILE* fp = std::fopen(fn, "wb")) {
                std::fprintf(fp, "P5\n%d %d\n65535\n", depth.w, depth.h);
                for (int i = 0; i < depth.w * depth.h; i++) {
                    int mm = std::max(0, std::min(65535, (int)std::lround(depth.d[i] * 10000)));   // 0.1 мм
                    std::fputc(mm >> 8, fp);
                    std::fputc(mm & 255, fp);
                }
                std::fclose(fp);
            }
        }
        Win w;
        w.q = q;
        w.validFrac = (double)ds.valid / (depth.w * depth.h);
        w.depth = std::move(depth);
        w.conf = std::move(conf);
        w.med = med;
        w.rgb = rgbs[reg[q]];
        win.push_back(std::move(w));
        fuseReady(false);
    }
    fuseReady(true);
    if (supTol > 0 && supPts > 0) {
        std::snprintf(buf, sizeof buf, "; согласие карт: оставлено %.0f%% точек", 100.0 * supKept / supPts);
        rep += buf;
    }
    if (in.progress) in.progress((int)reg.size(), (int)reg.size());
    Mesh m;
    vol.extract(m, fused >= 6 ? in.minW : 0.5f);
    removeSmallPieces(m, 300, 0.03);
    std::snprintf(buf, sizeof buf, "; глубина заново: %d из %d кадров (%.0f мс на кадр, точек в карте %.0f%%, вес взгляда %.2f), сшивание %.0f мс на кадр; вершин %d; всего %.1f с",
                  fused, tried, tried ? msDepth / tried : 0.0, fused ? 100 * validSum / fused : 0.0, wN ? wSum / wN : 0.0,
                  fused ? msFuse / fused : 0.0, m.nv(), (nowMs() - t0) / 1000);
    rep += buf;
    if (m.nf() == 0) return rep + " — модель пустая";
    if (norm(up) < 0.5) up = V3(0, -1, 0);
    up = normalized(up);
    std::snprintf(buf, sizeof buf, "scan3d up %.4f %.4f %.4f\ncomment scan3d box %.4f %.4f %.4f %.4f\ncomment scan3d refined",
                  up.x, up.y, up.z, cubeC.x, cubeC.y, cubeC.z, cubeSide);
    if (!writePlyMesh(m, in.outPly, buf)) return rep + " — модель не записалась";
    // положения, с которыми сшита модель, — для разбора
    std::string pp = in.outPly;
    size_t sl = pp.find_last_of('/');
    pp = (sl == std::string::npos ? std::string(".") : pp.substr(0, sl)) + "/refine_poses.csv";
    if (FILE* fp = std::fopen(pp.c_str(), "w")) {
        std::fprintf(fp, "id,r00,r01,r02,r10,r11,r12,r20,r21,r22,t0,t1,t2,k,fused\n");
        for (int i : reg) {
            const RKF& k = kfs[i];
            std::fprintf(fp, "%d", k.id);
            for (int q = 0; q < 9; q++) std::fprintf(fp, ",%.8f", k.P.R.m[q]);
            std::fprintf(fp, ",%.6f,%.6f,%.6f,%.5f,%d\n", k.P.t.x, k.P.t.y, k.P.t.z, k.k, k.fused ? 1 : 0);
        }
        std::fclose(fp);
    }
    if (okOut) *okOut = true;
    return rep;
}

} // namespace lf
