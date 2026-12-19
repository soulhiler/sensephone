// Повтор вплавления по сохранённым картам глубины настоящей съёмки (live_kf.zip: keyframes.csv, kf_NNNN.ppm,
// kf_NNNN_depth_mm.pgm). Положения — по слежению, как были на телефоне. Нужен, чтобы проверять приложение карт
// к модели на настоящих данных, без телефона.
//
//   lf_replay <папка kf> <live_log.txt> <режим> <папка вывода> [skip]
//   режим: none — без поправки; old — прежнее прикладывание (до 0.18); new — как на телефоне с 0.18;
//          file:<csv> — поправка каждой карты из файла (id, s, R 9 чисел, t 3 числа); fileal:<csv> — она же как начало
//          для прикладывания
//   skip — не вплавлять карты, которые видят построенное, но не сошлись с ним (иначе они дают второй слой)
//   Переменные окружения: LF_ALPHA (доля сдвига общей поправки к поправке карты), LF_MINWREL / LF_MINW (порог
//   «уже видели»), LF_SIG*, LF_MAX* (см. lf_align.h), LF_KFSTEP / LF_KFOFF (брать каждую k-ю карту),
//   LF_SUPPORT=<допуск> — фильтр согласия по 8 прошлым картам перед вплавлением, как вживую с 0.27 (0.015).
//   Живая съёмка 0.27 — режим none с LF_SUPPORT=0.015 (подгонка только измеряется).
//   Пишет replay.csv (по карте: сошлась ли, почему нет), replay_T.csv (поправка каждой карты), replay_model.ply.
//
//   Сборка: g++ -O2 -std=c++17 -pthread -Iapp/src/main/cpp tools/lf_replay.cpp app/src/main/cpp/lf_align.cpp \
//           app/src/main/cpp/lf_image.cpp app/src/main/cpp/lf_geom.cpp app/src/main/cpp/lf_dense.cpp -o lf_replay
#include "lf_align.h"
#include "lf_dense.h"
#include "lf_math.h"

#include <cstdio>
#include <deque>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace lf;

static bool readPgm16(const std::string& fn, ImgF& d) {
    FILE* f = std::fopen(fn.c_str(), "rb");
    if (!f) return false;
    char m[3] = {0};
    int w, h, mx;
    if (std::fscanf(f, "%2s %d %d %d", m, &w, &h, &mx) != 4) { std::fclose(f); return false; }
    std::fgetc(f);
    std::vector<uint8_t> b((size_t)w * h * 2);
    if (std::fread(b.data(), 1, b.size(), f) != b.size()) { std::fclose(f); return false; }
    std::fclose(f);
    d.alloc(w, h);
    for (int i = 0; i < w * h; i++) d.d[i] = ((b[i * 2] << 8) | b[i * 2 + 1]) / 1000.f;
    return true;
}

static bool readPpm(const std::string& fn, std::vector<uint8_t>& rgb, int& w, int& h) {
    FILE* f = std::fopen(fn.c_str(), "rb");
    if (!f) return false;
    char m[3] = {0};
    int mx;
    if (std::fscanf(f, "%2s %d %d %d", m, &w, &h, &mx) != 4) { std::fclose(f); return false; }
    std::fgetc(f);
    rgb.resize((size_t)w * h * 3);
    bool ok = std::fread(rgb.data(), 1, rgb.size(), f) == rgb.size();
    std::fclose(f);
    return ok;
}

// как на телефоне до 0.18: по значению расстояния в слое возле поверхности
static bool alignOld(const Volume& vol, const ImgF& depth, const Cam& K, const Pose& P, Sim3& T, double* before, double* after, int* used) {
    std::vector<V3> pts;
    const M3 Rwc = P.R.t();
    for (int y = 2; y < depth.h - 2; y += 3)
        for (int x = 2; x < depth.w - 2; x += 3) {
            float z = depth.at(x, y);
            if (z <= 0) continue;
            pts.push_back(Rwc * (K.ray(x, y) * z - P.t));
        }
    *used = 0;
    if (pts.size() < 300) return false;
    const double tr = vol.trunc, hub = 0.3 * tr;
    auto eval = [&](const Sim3& S, int& n) {
        double e = 0;
        n = 0;
        for (const V3& p : pts) {
            float f;
            V3 g;
            if (!vol.sample(S.apply(p), f, g, 2.f) || std::fabs(f) > 0.9f) continue;
            e += std::fabs(f) * tr;
            n++;
        }
        return n ? e / n : 1e9;
    };
    int n0;
    *before = eval(T, n0);
    if (n0 < 300 || n0 < 0.2 * pts.size()) { *used = n0; *after = *before; return false; }
    const double deadband = std::max(0.002, 0.25 * tr);
    if (*before < deadband) { *used = n0; *after = *before; return true; }
    Sim3 S = T;
    for (int it = 0; it < 10; it++) {
        double H[49] = {0}, g[7] = {0};
        int n = 0;
        for (const V3& p : pts) {
            V3 q = S.apply(p);
            float f;
            V3 gr;
            if (!vol.sample(q, f, gr, 2.f) || std::fabs(f) > 0.9f) continue;
            double r = f * tr;
            V3 G = gr * tr;
            double w = std::fabs(r) < hub ? 1.0 : hub / std::fabs(r);
            V3 jr = cross(q, G);
            double J[7] = {jr.x, jr.y, jr.z, G.x, G.y, G.z, dot(G, q)};
            for (int a = 0; a < 7; a++) {
                g[a] += w * J[a] * r;
                for (int b = 0; b < 7; b++) H[a * 7 + b] += w * J[a] * J[b];
            }
            n++;
        }
        if (n < 300) break;
        {
            const double sd2 = 0.002 * 0.002;
            const double sig[7] = {0.5 * M_PI / 180, 0.5 * M_PI / 180, 0.5 * M_PI / 180, 0.005, 0.005, 0.005, 0.01};
            Sim3 D;
            D.s = S.s / T.s;
            D.R = S.R * T.R.t();
            V3 dl = logSO3(D.R);
            V3 dtr = S.t - (D.R * T.t) * D.s;
            double cur[7] = {dl.x, dl.y, dl.z, dtr.x, dtr.y, dtr.z, std::log(D.s)};
            for (int a = 0; a < 7; a++) {
                double w = sd2 / (sig[a] * sig[a]);
                H[a * 8] += w;
                g[a] += w * cur[a];
            }
        }
        double tracev = 0;
        for (int a = 0; a < 7; a++) tracev += H[a * 8];
        for (int a = 0; a < 7; a++) H[a * 8] += 1e-4 * tracev / 7 + 1e-12;
        double L[49] = {0}, d[7];
        bool okc = true;
        for (int i = 0; i < 7 && okc; i++)
            for (int j = 0; j <= i; j++) {
                double sm = H[i * 7 + j];
                for (int k = 0; k < j; k++) sm -= L[i * 7 + k] * L[j * 7 + k];
                if (i == j) { if (sm <= 0) { okc = false; break; } L[i * 7 + i] = std::sqrt(sm); }
                else L[i * 7 + j] = sm / L[j * 7 + j];
            }
        if (!okc) break;
        double y[7];
        for (int i = 0; i < 7; i++) {
            double sm = -g[i];
            for (int k = 0; k < i; k++) sm -= L[i * 7 + k] * y[k];
            y[i] = sm / L[i * 7 + i];
        }
        for (int i = 6; i >= 0; i--) {
            double sm = y[i];
            for (int k = i + 1; k < 7; k++) sm -= L[k * 7 + i] * d[k];
            d[i] = sm / L[i * 7 + i];
        }
        V3 dth(d[0], d[1], d[2]), dt(d[3], d[4], d[5]);
        double es = std::exp(d[6]);
        M3 dR = expSO3(dth);
        S.R = orthonormalize(dR * S.R);
        S.t = (dR * S.t) * es + dt;
        S.s *= es;
        if (norm(dth) < 1e-5 && norm(dt) < 1e-5 && std::fabs(d[6]) < 1e-5) break;
    }
    int n1;
    *after = eval(S, n1);
    *used = n1;
    double dAng = angleOf(S.R * T.R.t()) * 180 / M_PI;
    double dSc = std::fabs(std::log(S.s / T.s));
    double dTr = norm(S.t - T.t);
    if (*after >= 0.85 * *before || n1 < 0.8 * n0 || dAng > 4 || dSc > 0.08 || dTr > 0.03) return false;
    T = S;
    return true;
}

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "lf_replay <kf dir> <live_log.txt> <none|old|new> <out dir> [skip]\n");
        return 1;
    }
    std::string dir = argv[1], logf = argv[2], mode = argv[3], out = argv[4];
    bool skip = argc > 5 && std::strcmp(argv[5], "skip") == 0;
    // из журнала: объём и смаз по картам
    V3 vc(0, 0, 1);
    double side = 1;
    std::map<int, double> blur;
    // Сохранённые карты глубины (до 0.18 включительно) записаны уже умноженными на масштаб поправки, с которой
    // их вплавили. Масштаб восстанавливается по журналу: до 0.18 — поправка после последнего приложения;
    // в 0.18 — своя поправка карты («масштаб ×» в строке карты), а у неприложившейся — сглаженная поправка
    // дрейфа (её масштаб: s ← s^0.7 · s_карты^0.3 после каждой приложившейся). LF_RAWDEPTH=1 — не делить.
    std::map<int, double> applied;
    {
        std::ifstream in(logf);
        std::string l;
        int cur = -1;
        double sOld = 1, sDrift = 1;
        while (std::getline(in, l)) {
            double a, b, c, s;
            if (std::sscanf(l.c_str(), "объём: центр (%lf %lf %lf), сторона %lf", &a, &b, &c, &s) == 4) { vc = V3(a, b, c); side = s; }
            int k;
            if (std::sscanf(l.c_str(), "глубина кадра %d:", &k) == 1) {
                cur = k;
                size_t at = l.find("; к модели: ");
                size_t ms = l.rfind("масштаб ×");
                const bool acc = at != std::string::npos && ms != std::string::npos && ms > at;
                const double x = acc ? std::atof(l.c_str() + ms + std::strlen("масштаб ×")) : 0;
                if (l.find(" парам, ") != std::string::npos || l.find("пар ") != std::string::npos) {   // 0.18
                    if (acc && x > 0) { applied[k] = x; sDrift = std::pow(sDrift, 0.7) * std::pow(x, 0.3); }
                    else applied[k] = sDrift;
                } else {                                                                                  // до 0.18
                    if (acc && x > 0) sOld = x;
                    applied[k] = sOld;
                }
            }
            double wm, bp;
            if (cur >= 0 && std::sscanf(l.c_str(), "   вес взгляда: средний %lf, смаз %lf", &wm, &bp) == 2) blur[cur] = bp;
        }
        if (std::getenv("LF_RAWDEPTH")) applied.clear();
        double mn = 1e9, mx = 0;
        for (auto& e : applied) { mn = std::min(mn, e.second); mx = std::max(mx, e.second); }
        if (!applied.empty()) std::printf("масштаб, с которым карты записаны: от ×%.3f до ×%.3f — делю обратно\n", mn, mx);
    }
    Volume vol;
    vol.init(vc, side, 128);
    if (const char* tv = std::getenv("LF_TRUNCVOX")) vol.trunc = (float)(std::atof(tv) * vol.vox);   // опыт: толщина слоя
    std::printf("объём: центр (%.3f %.3f %.3f), сторона %.3f м, ячейка %.1f мм; режим %s%s\n", vc.x, vc.y, vc.z, side, vol.vox * 1000,
                mode.c_str(), skip ? " + пропуск несогласных" : "");
    std::ifstream csv(dir + "/keyframes.csv");
    std::string line;
    std::getline(csv, line);
    if (line.find("ti_s") != std::string::npos && !applied.empty()) {   // с 0.19 глубина записана как посчитана
        applied.clear();
        std::printf("карты записаны без масштаба поправки (0.19+) — делить не нужно\n");
    }
    Sim3 corr, Ti;
    double wTypSum = 0;   // обычный вес карты — для порога «ячейку видели»
    int wTypN = 0;
    int n = 0, nAl = 0, nRej = 0, nSkip = 0;
    // режим file: поправка для каждой карты из файла (id, s, R 9 чисел, t 3 числа) — например, по положениям снимков
    std::map<int, Sim3> fileCorr;
    bool fileAlign = mode.rfind("fileal:", 0) == 0;
    if (mode.rfind("file:", 0) == 0 || fileAlign) {
        std::ifstream fc(mode.substr(mode.find(':') + 1));
        std::string l;
        while (std::getline(fc, l)) {
            std::vector<double> v;
            std::stringstream s2(l);
            std::string t2;
            while (std::getline(s2, t2, ',')) v.push_back(std::atof(t2.c_str()));
            if (v.size() < 14) continue;
            Sim3 S;
            S.s = v[1];
            for (int q = 0; q < 9; q++) S.R.m[q] = v[2 + q];
            S.t = V3(v[11], v[12], v[13]);
            fileCorr[(int)v[0]] = S;
        }
        std::printf("поправок из файла: %d\n", (int)fileCorr.size());
    }
    FILE* fo = std::fopen((out + "/replay.csv").c_str(), "w");
    FILE* ft = std::fopen((out + "/replay_T.csv").c_str(), "w");   // id, s, R(9), t(3), середина карты (3) — поправка, с которой вплавлена
    std::fprintf(fo, "id,t_ns,ok,pts,pairs0,pairs,rms0_mm,rms1_mm,move_mm,rot_deg,scale,cs,cr_deg,why,fused\n");
    while (std::getline(csv, line)) {
        std::vector<double> v;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) v.push_back(std::atof(tok.c_str()));
        if (v.size() < 18) continue;
        int id = (int)v[0];
        {
            static const int kstep = std::getenv("LF_KFSTEP") ? std::atoi(std::getenv("LF_KFSTEP")) : 1;
            static const int koff = std::getenv("LF_KFOFF") ? std::atoi(std::getenv("LF_KFOFF")) : 0;
            static int seen = 0;
            if (kstep > 1 && (seen++ % kstep) != koff) continue;
        }
        long long tns = std::atoll(line.substr(line.find(',') + 1).c_str());
        Cam K;
        K.fx = v[2]; K.fy = v[3]; K.cx = v[4]; K.cy = v[5];
        Pose P;
        for (int q = 0; q < 9; q++) P.R.m[q] = v[6 + q];
        P.t = V3(v[15], v[16], v[17]);
        char fn[512];
        std::snprintf(fn, sizeof fn, "%s/kf_%04d_depth_mm.pgm", dir.c_str(), id);
        ImgF depth;
        if (!readPgm16(fn, depth)) continue;
        if (applied.count(id) && applied[id] > 0 && applied[id] != 1.0)
            for (float& z : depth.d) z = (float)(z / applied[id]);
        if (const char* gs = std::getenv("LF_STEEP")) {   // опыт: убрать «перепонки» — точки с крутым скачком глубины к соседу
            const float thr = (float)std::atof(gs);
            ImgF d0 = depth;
            int cut = 0;
            for (int y = 1; y < depth.h - 1; y++)
                for (int x = 1; x < depth.w - 1; x++) {
                    float z = d0.at(x, y);
                    if (z <= 0) continue;
                    float m = 0;
                    const float nb[4] = {d0.at(x + 1, y), d0.at(x - 1, y), d0.at(x, y + 1), d0.at(x, y - 1)};
                    for (float zn : nb) if (zn > 0) m = std::max(m, std::fabs(zn - z));
                    if (m > thr * z) { depth.d[(size_t)y * depth.w + x] = 0; cut++; }
                }
            static long long cutAll = 0, allPts = 0;
            cutAll += cut;
            for (float z : d0.d) allPts += z > 0;
            if (id % 50 == 0) std::printf("   крутых точек убрано: %.1f%%\n", 100.0 * cutAll / std::max(1LL, allPts));
        }
        K.w = depth.w;
        K.h = depth.h;
        if (const char* sp = std::getenv("LF_SUPPORT")) {   // фильтр согласия по прошлым картам (как вживую с 0.27)
            struct Past { ImgF d; Cam K; Pose P; };
            static std::deque<Past> past;
            static long long keptAll = 0, ptsAll = 0;
            std::vector<SupportMap> nb;
            for (int back : {1, 2, 3, 4, 6, 8, 10, 12})
                if ((int)past.size() >= back) {
                    const Past& p = past[past.size() - back];
                    nb.push_back({&p.d, p.K, p.P});
                }
            ImgF flt;
            SupportStats sst;
            supportFilter(depth, K, P, nb, (float)std::atof(sp), 2, flt, sst, 2);
            past.push_back({depth, K, P});
            if (past.size() > 12) past.pop_front();
            keptAll += sst.kept;
            ptsAll += sst.points;
            if (id % 50 == 0) std::printf("   фильтр согласия: оставлено %.0f%%\n", 100.0 * keptAll / std::max(1LL, ptsAll));
            depth = flt;
        }
        std::vector<uint8_t> rgb;
        int cw, ch;
        std::snprintf(fn, sizeof fn, "%s/kf_%04d.ppm", dir.c_str(), id);
        if (!readPpm(fn, rgb, cw, ch)) continue;
        // вес точки: как на телефоне (уверенность совпадения не сохранена — 1)
        std::vector<float> zs;
        for (float z : depth.d) if (z > 0) zs.push_back(z);
        if (zs.size() < 200) continue;
        std::nth_element(zs.begin(), zs.begin() + zs.size() / 2, zs.end());
        double med = zs[zs.size() / 2];
        double bp = blur.count(id) ? blur[id] : 1.0;
        float wBlur = 1.f / (1.f + (float)(bp * bp) / 2.25f);
        ImgF wimg;
        wimg.alloc(depth.w, depth.h);
        for (int y = 1; y < depth.h - 1; y++)
            for (int x = 1; x < depth.w - 1; x++) {
                float z = depth.at(x, y);
                if (z <= 0) continue;
                float zr = depth.at(x + 1, y), zl = depth.at(x - 1, y), zd = depth.at(x, y + 1), zu = depth.at(x, y - 1);
                V3 c = K.ray(x, y) * z;
                V3 dx = zr > 0 ? K.ray(x + 1, y) * zr - c : (zl > 0 ? c - K.ray(x - 1, y) * zl : V3());
                V3 dy = zd > 0 ? K.ray(x, y + 1) * zd - c : (zu > 0 ? c - K.ray(x, y - 1) * zu : V3());
                V3 nn = cross(dx, dy);
                double nl = norm(nn);
                float cosA = nl > 1e-12 ? (float)std::fabs(dot(nn, c) / (nl * norm(c))) : 0.5f;
                float wAng = std::max(0.f, std::min(1.f, (cosA - 0.15f) / 0.85f));
                float rel = (float)(med / z);
                wimg.d[(size_t)y * depth.w + x] = wAng * std::min(2.f, rel * rel) * wBlur;
            }
        bool ok = false, fuse = true;
        if (!fileCorr.empty()) {
            auto it = fileCorr.find(id);
            if (it == fileCorr.end()) { n++; continue; }
            corr = it->second;
        }
        AlignStats st;
        double e0 = 0, e1 = 0;
        int used = 0;
        if (n >= 4 && mode == "old") {
            ok = alignOld(vol, depth, K, P, corr, &e0, &e1, &used);
            st.pairs = used;
            st.rms0 = e0;
            st.rms1 = e1;
        } else if (n >= 4 && mode == "probe") {
            // проба: вплавлять без поправки, а приложение только посчитать — какой шаг попросила бы карта
            AlignParams prm;
            alignParamsFromEnv(prm);
            if (prm.minWRel > 0 && wTypN > 0) prm.minW = (float)std::max(0.02, prm.minWRel * wTypSum / wTypN);
            Sim3 Tp = corr;
            if (const char* dd = std::getenv("LF_DUMPID"))
                if (std::atoi(dd) == id) g_alignDump = std::fopen((out + "/pairs_" + std::to_string(id) + ".csv").c_str(), "w");
            ok = alignProjective(vol, depth, K, P, Tp, prm, st, 2);
        } else if (n >= 4 && (mode == "new" || fileAlign)) {
            AlignParams prm;
            alignParamsFromEnv(prm);
            // corr — сглаженный дрейф; карта прикладывается от него и вплавляется со своей поправкой Ti,
            // а дрейф сдвигается к Ti на долю alpha (1 — как раньше: следующая карта начинает от поправки прошлой)
            if (prm.minWRel > 0 && wTypN > 0) prm.minW = (float)std::max(0.02, prm.minWRel * wTypSum / wTypN);
            if (n < prm.scaleFrom) prm.sigScale = 1e-5;   // пока модель видна с немногих мест — масштаб не трогать
            Ti = corr;
            ok = alignProjective(vol, depth, K, P, Ti, prm, st, 2);
            static const double driftS = std::getenv("LF_DRIFTS") ? std::atof(std::getenv("LF_DRIFTS")) : -1;   // доля масштаба в дрейфе
            if (ok) corr = blendToward(corr, Ti, prm.drift, Ti.apply(st.pc), driftS);
            // карта видит построенное, но не сошлась — не вплавлять (иначе второй слой). Режим skip: только при скачке
            // или если стало хуже; если карта видит новое место — вплавлять.
            if (!ok && skip && (std::strcmp(st.why, "слишком большой скачок") == 0 || std::strcmp(st.why, "не стало лучше") == 0)) fuse = false;
        }
        if (n >= 4 && mode != "none") (ok ? nAl : nRej)++;
        if (!(n >= 4 && (mode == "new" || fileAlign))) Ti = corr;   // в пробе — без поправки
        if (fuse) {
            Pose Pm = Ti.mapPose(P);
            ImgF d2 = depth;
            for (float& z : d2.d) z *= (float)Ti.s;
            Cam Kc = K;
            vol.integrate(d2, wimg, K, Pm, rgb, Kc, 2);
            double ws = 0;
            int wn = 0;
            for (float wv : wimg.d) if (wv > 0) { ws += wv; wn++; }
            if (wn) { wTypSum += ws / wn; wTypN++; }
        } else nSkip++;
        {
            V3 pc;
            int k = 0;
            const M3 Rwc = P.R.t();
            for (int y = 0; y < depth.h; y += 4)
                for (int x = 0; x < depth.w; x += 4) {
                    float z = depth.at(x, y);
                    if (z <= 0) continue;
                    pc += Rwc * (K.ray(x, y) * z - P.t);
                    k++;
                }
            if (k) pc = pc / (double)k;
            std::fprintf(ft, "%d,%.6f", id, Ti.s);
            for (int q = 0; q < 9; q++) std::fprintf(ft, ",%.7f", Ti.R.m[q]);
            std::fprintf(ft, ",%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n", Ti.t.x, Ti.t.y, Ti.t.z, pc.x, pc.y, pc.z);
        }
        std::fprintf(fo, "%d,%lld,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.3f,%.4f,%.4f,%.3f,%s,%d\n", id, tns, ok, st.pts, st.pairs0, st.pairs,
                     st.rms0 * 1000, st.rms1 * 1000, st.moveMm, st.rotDeg, st.scale, corr.s, angleOf(corr.R) * 180 / M_PI, st.why, fuse);
        n++;
    }
    std::fclose(fo);
    std::fclose(ft);
    Mesh m;
    vol.extract(m, 1.5f);
    removeSmallPieces(m, 300, 0.03);
    writePlyMesh(m, out + "/replay_model.ply");
    std::printf("карт %d, приложено %d, не приложилось %d, не вплавлено %d; поправка к концу: масштаб ×%.3f, поворот %.2f°; вершин %d\n", n,
                nAl, nRej, nSkip, corr.s, angleOf(corr.R) * 180 / M_PI, m.nv());
    return 0;
}
