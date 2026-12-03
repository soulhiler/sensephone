// Пересчёт карт глубины по сохранённым ключевым кадрам тем же кодом, что на телефоне (computeDepth).
// Нужен, чтобы выяснить, откуда «кривизна» карт (Г-8): от положений кадров или от выбора опор.
//
// Запуск: lf_redepth <папка kf> <live_log.txt> <папка вывода> [положения.csv]
//   папка kf — keyframes.csv и kf_NNNN.ppm (как в разборе); из журнала берутся глубина кадра и диапазон перебора;
//   положения.csv — по строке на кадр: id, R (9 чисел, мир→камера), t (3 числа)[, s] — вместо положений слежения
//   (например, по снимкам); s — во сколько раз сжать диапазон глубин (если положения в других единицах).
// Переменные: LF_RATIO — желаемая база к глубине (0.10, как на телефоне), LF_RMIN/LF_RMAX — допуск (0.03/0.30),
//   LF_BOTH=1 — опоры с обеих сторон по времени, LF_NSRC — сколько опор (2), LF_WIN — окно поиска опор
//   в номерах ключевых кадров (40), LF_EVERY — считать каждую N-ю карту (1).
// Пишет kf_NNNN_depth_mm.pgm (как на телефоне) и копию keyframes.csv; в конце — сколько опор и какая база.
#include "lf_dense.h"
#include "lf_math.h"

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
#include <string>
#include <vector>

using namespace lf;

struct KF {
    int id = 0;
    Cam K;
    Pose P;
    double med = 0, dmin = 0, dmax = 0, rangeScale = 1;
    std::shared_ptr<const ImgF> gray;
};

static bool readPpmGray(const std::string& fn, ImgF& g) {
    FILE* f = std::fopen(fn.c_str(), "rb");
    if (!f) return false;
    char m[3] = {0};
    int w, h, mx;
    if (std::fscanf(f, "%2s %d %d %d", m, &w, &h, &mx) != 4) { std::fclose(f); return false; }
    std::fgetc(f);
    std::vector<uint8_t> rgb((size_t)w * h * 3);
    bool ok = std::fread(rgb.data(), 1, rgb.size(), f) == rgb.size();
    std::fclose(f);
    if (!ok) return false;
    g.alloc(w, h);
    for (int i = 0; i < w * h; i++) g.d[i] = 0.299f * rgb[i * 3] + 0.587f * rgb[i * 3 + 1] + 0.114f * rgb[i * 3 + 2];
    return true;
}

static double envd(const char* n, double d) { const char* v = std::getenv(n); return v ? std::atof(v) : d; }

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "lf_redepth <папка kf> <live_log.txt> <папка вывода> [положения.csv]\n");
        return 1;
    }
    const std::string dir = argv[1], logFn = argv[2], out = argv[3];
    const double target = envd("LF_RATIO", 0.10), rmin = envd("LF_RMIN", 0.03), rmax = envd("LF_RMAX", 0.30);
    const bool both = envd("LF_BOTH", 0) > 0;
    const int nsrc = (int)envd("LF_NSRC", 2), win = (int)envd("LF_WIN", 40), every = std::max(1, (int)envd("LF_EVERY", 1));

    std::vector<KF> kfs;
    std::map<int, int> byId;
    {
        std::ifstream csv(dir + "/keyframes.csv");
        std::string line;
        std::getline(csv, line);
        while (std::getline(csv, line)) {
            std::vector<double> v;
            std::stringstream ss(line);
            std::string tok;
            while (std::getline(ss, tok, ',')) v.push_back(std::atof(tok.c_str()));
            if (v.size() < 18) continue;
            KF k;
            k.id = (int)v[0];
            k.K.fx = v[2]; k.K.fy = v[3]; k.K.cx = v[4]; k.K.cy = v[5];
            for (int q = 0; q < 9; q++) k.P.R.m[q] = v[6 + q];
            k.P.t = V3(v[15], v[16], v[17]);
            byId[k.id] = (int)kfs.size();
            kfs.push_back(k);
        }
    }
    {   // журнал: глубина кадра (для выбора опор) и диапазон перебора, как на телефоне
        std::ifstream lg(logFn);
        std::string line;
        while (std::getline(lg, line)) {
            int id = 0, n = 0;
            float a = 0;
            if (std::sscanf(line.c_str(), "ключевой %d:", &id) == 1) {
                size_t p = line.rfind("глубина ");
                auto it = byId.find(id);
                if (p != std::string::npos && it != byId.end()) kfs[it->second].med = std::atof(line.c_str() + p + std::strlen("глубина "));
            } else if (std::sscanf(line.c_str(), "глубина кадра %d: опор %d, диапазон %f", &id, &n, &a) == 3) {
                size_t p = line.find("–", line.find("диапазон"));
                auto it = byId.find(id);
                if (p != std::string::npos && it != byId.end()) {
                    kfs[it->second].dmin = a;
                    kfs[it->second].dmax = std::atof(line.c_str() + p + std::strlen("–"));
                }
            }
        }
    }
    int replaced = 0;
    if (argc > 4) {
        std::ifstream pc(argv[4]);
        std::string line;
        while (std::getline(pc, line)) {
            std::vector<double> v;
            std::stringstream ss(line);
            std::string tok;
            while (std::getline(ss, tok, ',')) v.push_back(std::atof(tok.c_str()));
            if (v.size() < 13) continue;
            auto it = byId.find((int)v[0]);
            if (it == byId.end()) continue;
            KF& k = kfs[it->second];
            for (int q = 0; q < 9; q++) k.P.R.m[q] = v[1 + q];
            k.P.t = V3(v[10], v[11], v[12]);
            if (v.size() > 13) k.rangeScale = v[13];
            replaced++;
        }
        std::printf("положения из файла: %d из %d кадров\n", replaced, (int)kfs.size());
    }
    for (KF& k : kfs) {
        ImgF g;
        char fn[512];
        std::snprintf(fn, sizeof fn, "%s/kf_%04d.ppm", dir.c_str(), k.id);
        if (readPpmGray(fn, g)) {
            k.K.w = g.w;
            k.K.h = g.h;
            k.gray = std::make_shared<const ImgF>(std::move(g));
        }
    }
    {
        std::ifstream src(dir + "/keyframes.csv");
        std::ofstream dst(out + "/keyframes.csv");
        dst << src.rdbuf();
    }
    std::printf("опоры: база/глубина %.2f (допуск %.2f–%.2f), %s, до %d опор, окно %d\n", target, rmin, rmax,
                both ? "с обеих сторон" : "только прошлые", nsrc, win);
    DenseParams prm;
    prm.threads = 8;
    int done = 0, skipped = 0;
    double sumRatio = 0, sumN = 0, msAll = 0;
    for (size_t ki = 0; ki < kfs.size(); ki += every) {
        const KF& k = kfs[ki];
        if (!k.gray || k.med <= 0 || k.dmax <= k.dmin) { skipped++; continue; }
        const V3 Ck = k.P.center();
        const V3 zk = k.P.R.t() * V3(0, 0, 1);
        const double med = k.med / k.rangeScale;
        struct Cnd { double score, ratio; size_t i; int side; };
        std::vector<Cnd> cnd;
        for (size_t i = 0; i < kfs.size(); i++) {
            const KF& o = kfs[i];
            if (i == ki || !o.gray) continue;
            const int d = o.id - k.id;
            if (d < -win || d > win || (!both && d > 0)) continue;
            double ratio = norm(Ck - o.P.center()) / std::max(1e-6, med);
            double ang = std::acos(std::max(-1.0, std::min(1.0, dot(zk, o.P.R.t() * V3(0, 0, 1))))) * 180 / M_PI;
            if (ratio >= rmin && ratio <= rmax && ang < 35) cnd.push_back({std::fabs(ratio - target), ratio, i, d < 0 ? -1 : 1});
        }
        std::sort(cnd.begin(), cnd.end(), [](const Cnd& a, const Cnd& b) { return a.score < b.score; });
        std::vector<size_t> pick;
        std::vector<double> pr;
        auto farFromPicked = [&](size_t i) {
            for (size_t p : pick)
                if (norm(kfs[i].P.center() - kfs[p].P.center()) <= 0.03 * med) return false;
            return true;
        };
        if (both) {   // лучшая прошлая и лучшая будущая, дальше — по очереди
            for (int side : {-1, 1})
                for (const Cnd& c : cnd)
                    if (c.side == side && (int)pick.size() < nsrc && farFromPicked(c.i)) { pick.push_back(c.i); pr.push_back(c.ratio); break; }
        }
        for (const Cnd& c : cnd) {
            if ((int)pick.size() >= nsrc) break;
            if (std::find(pick.begin(), pick.end(), c.i) != pick.end() || !farFromPicked(c.i)) continue;
            pick.push_back(c.i);
            pr.push_back(c.ratio);
        }
        if (pick.empty()) { skipped++; continue; }
        DepthView ref;
        ref.gray = k.gray;
        ref.K = k.K;
        ref.P = k.P;
        std::vector<DepthView> sv(pick.size());
        std::vector<const DepthView*> src;
        for (size_t q = 0; q < pick.size(); q++) {
            sv[q].gray = kfs[pick[q]].gray;
            sv[q].K = kfs[pick[q]].K;
            sv[q].P = kfs[pick[q]].P;
            src.push_back(&sv[q]);
        }
        ImgF depth, conf;
        DenseStats st;
        auto t0 = std::chrono::steady_clock::now();
        bool ok = computeDepth(ref, src, (float)(k.dmin / k.rangeScale), (float)(k.dmax / k.rangeScale), prm, depth, conf, st);
        msAll += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (!ok) { skipped++; continue; }
        char fn[512];
        std::snprintf(fn, sizeof fn, "%s/kf_%04d_depth_mm.pgm", out.c_str(), k.id);
        if (FILE* fp = std::fopen(fn, "wb")) {
            std::fprintf(fp, "P5\n%d %d\n65535\n", depth.w, depth.h);
            std::vector<uint8_t> b((size_t)depth.w * depth.h * 2);
            for (int i = 0; i < depth.w * depth.h; i++) {
                int mm = std::max(0, std::min(65535, (int)std::lround(depth.d[i] * k.rangeScale * 1000)));   // в единицах слежения
                b[i * 2] = (uint8_t)(mm >> 8);
                b[i * 2 + 1] = (uint8_t)(mm & 255);
            }
            std::fwrite(b.data(), 1, b.size(), fp);
            std::fclose(fp);
        }
        done++;
        sumN += pick.size();
        for (double r : pr) sumRatio += r;
    }
    std::printf("карт пересчитано %d, пропущено %d; опор в среднем %.2f, база/глубина в среднем %.3f; %.0f мс на карту\n", done, skipped,
                done ? sumN / done : 0.0, sumN ? sumRatio / sumN : 0.0, done ? msAll / done : 0.0);
    return 0;
}
