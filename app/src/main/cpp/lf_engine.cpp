#include "lf_engine.h"

#include <sys/stat.h>

#include <chrono>
#include <cstdarg>
#include <cstdlib>

namespace lf {

static double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static const double DEG = 180.0 / M_PI;

Engine::Engine(const Config& c) : cfg_(c) {
    K_.fx = c.fx; K_.fy = c.fy; K_.cx = c.cx; K_.cy = c.cy; K_.w = c.w; K_.h = c.h;
    Kh_ = K_.scaled(0.5);
    // оси камеры через оси телефона для основной (задней) камеры: z камеры = −z телефона,
    // в плоскости экрана — поворот на угол установки матрицы
    Pcd_[0] = M3::rows(1, 0, 0, 0, -1, 0, 0, 0, -1);
    Pcd_[1] = M3::rows(0, -1, 0, -1, 0, 0, 0, 0, -1);
    Pcd_[2] = M3::rows(-1, 0, 0, 0, 1, 0, 0, 0, -1);
    Pcd_[3] = M3::rows(0, 1, 0, 1, 0, 0, 0, 0, -1);
    axis_ = ((c.sensorOrientation / 90) % 4 + 4) % 4;
    if (!cfg_.workDir.empty()) {
        mkdir(cfg_.workDir.c_str(), 0777);
        if (cfg_.saveKF) mkdir((cfg_.workDir + "/kf").c_str(), 0777);
        log_ = std::fopen((cfg_.workDir + "/live_log.txt").c_str(), "w");
    }
    logf("Scan3D живая модель: кадр %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f, фокус %.3f м, матрица %d°, объём %d³",
         c.w, c.h, c.fx, c.fy, c.cx, c.cy, c.focusM, c.sensorOrientation, c.volN);
    st_.focusM = c.focusM;
    if (!cfg_.sync) {
        trk_ = std::thread(&Engine::trackLoop, this);
        map_ = std::thread(&Engine::mapLoop, this);
    }
}

Engine::~Engine() {
    if (!cfg_.sync) {
        { std::lock_guard<std::mutex> l(fm_); stop_ = true; pending_.reset(); }
        fcv_.notify_all();
        if (trk_.joinable()) trk_.join();
        { std::lock_guard<std::mutex> l(jm_); mapStop_ = true; jobs_.clear(); }
        jcv_.notify_all();
        if (map_.joinable()) map_.join();
    }
    if (log_) std::fclose(log_);
}

void Engine::logf(const char* fmt, ...) {
    if (!log_) return;
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(log_, fmt, ap);
    va_end(ap);
    std::fputc('\n', log_);
    std::fflush(log_);
}

// ---------------------------------------------------------------- гироскоп

void Engine::gyro(int64_t t, float x, float y, float z) {
    std::lock_guard<std::mutex> l(gm_);
    g_.emplace_back(t, V3(x, y, z));
    while (!g_.empty() && g_.front().first < t - 4000000000LL) g_.pop_front();
}

M3 Engine::gyroBetween(int64_t t0, int64_t t1, bool* gap) {
    std::lock_guard<std::mutex> l(gm_);
    M3 R = M3::I();
    *gap = false;
    if (g_.size() < 2 || t1 <= t0) { *gap = true; return R; }
    if (g_.front().first > t0) {
        R = expSO3(g_.front().second * ((double)(g_.front().first - t0) * 1e-9)) * R;
        if (g_.front().first > t1) { *gap = true; return M3::I(); }
    }
    for (size_t i = 0; i + 1 < g_.size(); i++) {
        int64_t a = g_[i].first, b = g_[i + 1].first;
        int64_t lo = std::max(a, t0), hi = std::min(b, t1);
        if (hi <= lo) continue;
        V3 w = (g_[i].second + g_[i + 1].second) * 0.5;
        R = R * expSO3(w * ((double)(hi - lo) * 1e-9));
    }
    if (g_.back().first < t1) {
        if (t1 - g_.back().first > 30000000LL) *gap = true;
        int64_t lo = std::max(g_.back().first, t0);
        R = R * expSO3(g_.back().second * ((double)(t1 - lo) * 1e-9));
    }
    return orthonormalize(R);
}

void Engine::setUp(double ux, double uy, double uz) {
    std::lock_guard<std::mutex> l(sm_);
    upDev_ = normalized(V3(ux, uy, uz));
}

// ---------------------------------------------------------------- приём кадра

bool Engine::frame(int64_t t, const uint8_t* Y, int ys, const uint8_t* U, const uint8_t* V, int uvs, int uvps) {
    if (finished_) return false;
    frames_++;
    std::unique_ptr<FrameData> fd(new FrameData());
    fd->t = t;
    const int w = cfg_.w, h = cfg_.h;
    fd->gray.alloc(w, h);
    for (int y = 0; y < h; y++) {
        const uint8_t* s = Y + (size_t)y * ys;
        float* d = fd->gray.row(y);
        for (int x = 0; x < w; x++) d[x] = s[x];
    }
    const int hw = w / 2, hh = h / 2;
    fd->rgbHalf.resize((size_t)hw * hh * 3);
    for (int y = 0; y < hh; y++)
        for (int x = 0; x < hw; x++) {
            const uint8_t* y0 = Y + (size_t)(2 * y) * ys + 2 * x;
            float yy = 0.25f * (y0[0] + y0[1] + y0[ys] + y0[ys + 1]);
            float u = U ? (float)U[(size_t)y * uvs + (size_t)x * uvps] - 128.f : 0.f;
            float v = V ? (float)V[(size_t)y * uvs + (size_t)x * uvps] - 128.f : 0.f;
            float r = yy + 1.402f * v, g = yy - 0.344f * u - 0.714f * v, b = yy + 1.772f * u;
            uint8_t* o = &fd->rgbHalf[((size_t)y * hw + x) * 3];
            o[0] = (uint8_t)std::max(0.f, std::min(255.f, r));
            o[1] = (uint8_t)std::max(0.f, std::min(255.f, g));
            o[2] = (uint8_t)std::max(0.f, std::min(255.f, b));
        }
    if (cfg_.sync) {
        process(*fd);
        return true;
    }
    {
        std::lock_guard<std::mutex> l(fm_);
        if (stop_) return false;
        if (pending_) dropped_++;
        pending_ = std::move(fd);
    }
    fcv_.notify_one();
    return true;
}

void Engine::trackLoop() {
    for (;;) {
        std::unique_ptr<FrameData> f;
        {
            std::unique_lock<std::mutex> l(fm_);
            fcv_.wait(l, [&] { return stop_ || pending_; });
            if (!pending_) break;
            f = std::move(pending_);
            busy_ = true;
        }
        try {
            process(*f);
        } catch (const std::exception& e) {
            logf("ошибка слежения: %s", e.what());
        }
        {
            std::lock_guard<std::mutex> l(fm_);
            busy_ = false;
            if (stop_ && !pending_) break;
        }
    }
}

// ---------------------------------------------------------------- слежение

void Engine::process(FrameData& f) {
    const double t0 = nowMs();
    Pyr pyr;
    pyr.build(f.gray, 4);
    if (state_ == 0) {
        startKF0(f, pyr);
    } else {
        double dt = (f.t - prevT_) * 1e-9;
        if (dt <= 0) return;
        bool gap = false;
        M3 Rd = gyroBetween(prevT_, f.t, &gap);
        const M3& P = Pcd_[axis_];
        M3 Rc = P * Rd * P.t();  // поворот камеры от прошлого кадра к этому, в осях прошлого
        Pose pred;
        pred.R = orthonormalize(Rc.t() * cur_.R);
        V3 Cp = cur_.center() + vel_ * dt;
        pred.t = -(pred.R * Cp);
        if (state_ == 1) Rdev0_ = Rdev0_ * Rd;
        if (state_ == 3) {
            V3 C = cur_.center();
            cur_.R = pred.R;
            cur_.t = -(cur_.R * C);
            relocalize(f, pyr);
        } else {
            std::vector<P2> pa(tracks_.size()), pb(tracks_.size());
            const M3 RcT = Rc.t();
            for (size_t i = 0; i < tracks_.size(); i++) {
                const Track& tr = tracks_[i];
                pa[i] = tr.p;
                double u, v;
                bool okp = false;
                if (state_ == 2 && tr.mp >= 0) okp = K_.proj(pred.toCam(mps_[tr.mp].X), u, v);
                if (!okp) okp = K_.proj(RcT * K_.ray(tr.p.x, tr.p.y), u, v);
                pb[i] = okp ? P2((float)u, (float)v) : tr.p;
            }
            std::vector<uint8_t> ok;
            klt(prev_, pyr, pa, pb, ok);
            // обратная проверка: от найденного места назад должно прийти в исходное
            std::vector<P2> fa, fb;
            std::vector<int> map;
            for (size_t i = 0; i < ok.size(); i++)
                if (ok[i]) { fa.push_back(pb[i]); fb.push_back(pa[i]); map.push_back((int)i); }
            std::vector<uint8_t> ok2;
            klt(pyr, prev_, fa, fb, ok2);
            for (size_t k = 0; k < map.size(); k++) {
                int i = map[k];
                float dx = fb[k].x - pa[i].x, dy = fb[k].y - pa[i].y;
                if (!ok2[k] || dx * dx + dy * dy > 1.0f) ok[i] = 0;
            }
            std::vector<Track> kept;
            kept.reserve(tracks_.size());
            for (size_t i = 0; i < tracks_.size(); i++)
                if (ok[i]) { Track tr = tracks_[i]; tr.p = pb[i]; kept.push_back(tr); }
            tracks_.swap(kept);
            if (state_ == 1) {
                if (!tryInit(f, pyr)) {
                    double since = (f.t - kf0T_) * 1e-9;
                    if (since > 3.0 || tracks_.size() < 50) {
                        logf("начало не сложилось за %.1f с (точек %d) — заново", since, (int)tracks_.size());
                        state_ = 0;
                        startKF0(f, pyr);
                    }
                }
            } else if (state_ == 2) {
                trackPose(f, pyr, Rc, dt);
            }
        }
    }
    prevT_ = f.t;
    prev_ = std::move(pyr);

    // для экрана
    const double t1 = nowMs();
    std::lock_guard<std::mutex> l(sm_);
    fpsT_.push_back(t1);
    while (!fpsT_.empty() && fpsT_.front() < t1 - 1000) fpsT_.erase(fpsT_.begin());
    st_.fps = (double)fpsT_.size();
    st_.state = state_;
    st_.tracks = (int)tracks_.size();
    int mt = 0;
    shownTracks_.clear();
    for (const Track& tr : tracks_) {
        bool m = tr.mp >= 0;
        mt += m;
        shownTracks_.push_back(tr.p.x);
        shownTracks_.push_back(tr.p.y);
        shownTracks_.push_back(m ? 1.f : 0.f);
    }
    st_.mapTracks = mt;
    st_.kfs = (int)kfs_.size();
    st_.msTrack = st_.msTrack * 0.8 + (t1 - t0) * 0.2;
    st_.axis = axis_;
    st_.frames = frames_;
    st_.dropped = dropped_;
    st_.volSide = volSide_;
    shownPose_ = cur_;
    poseOk_ = state_ == 2;
}

void Engine::startKF0(FrameData& f, const Pyr& pyr) {
    std::vector<P2> pts;
    detectCorners(pyr.lv[0], pyr.gx[0], pyr.gy[0], {}, 300, pts);
    if (pts.size() < 60) return;
    tracks_.clear();
    mps_.clear();
    kfs_.clear();
    traj_.clear();
    KeyFrame k;
    k.id = 0;
    k.t = f.t;
    k.half = std::make_shared<const ImgF>(pyr.lv[1]);
    k.rgb = std::make_shared<std::vector<uint8_t>>(f.rgbHalf);
    kfs_.push_back(k);
    for (const P2& p : pts) {
        Track tr;
        tr.p = p;
        tr.kfA = 0;
        tr.pa = p;
        tracks_.push_back(tr);
    }
    cur_ = Pose();
    vel_ = V3();
    Rdev0_ = M3::I();
    kf0T_ = f.t;
    state_ = 1;
    initTries_ = 0;
    logf("первый кадр: углов %d", (int)pts.size());
}

bool Engine::tryInit(FrameData& f, const Pyr& pyr) {
    std::vector<V3> x0, xk;
    std::vector<int> ids;
    for (size_t i = 0; i < tracks_.size(); i++) {
        const Track& tr = tracks_[i];
        if (tr.kfA != 0) continue;
        x0.push_back(K_.ray(tr.pa.x, tr.pa.y));
        xk.push_back(K_.ray(tr.p.x, tr.p.y));
        ids.push_back((int)i);
    }
    const int n = (int)x0.size();
    if (n < 40) return false;
    // Оси гироскопа — строго по углу установки матрицы. Подбор «лучших» осей по точкам ошибался:
    // при неверных осях кажущийся сдвиг больше, и выбор уходил к ним (съёмка весов, 30.11.2026).
    const int bestA = axis_;
    const M3 Ra = Pcd_[bestA] * Rdev0_ * Pcd_[bestA].t();
    std::vector<double> par(n);
    for (int i = 0; i < n; i++)
        par[i] = std::acos(std::max(-1.0, std::min(1.0, dot(normalized(x0[i]), normalized(Ra * xk[i]))))) * DEG;
    const double parAnalytic = medianOf(par);
    {
        std::lock_guard<std::mutex> l(sm_);
        st_.initParallax = parAnalytic;
    }
    if (parAnalytic < 2.0) return false;
    initTries_++;
    V3 bestC;
    std::vector<uint8_t> bestInl;
    if (!initTwoView(K_, Ra, x0, xk, bestC, bestInl, 1.5, rng_)) return false;
    int bestCnt = 0;
    for (uint8_t v : bestInl) bestCnt += v;
    if (bestCnt < std::max(30, (int)(0.55 * n))) {
        logf("проба начала: согласных %d из %d — мало", bestCnt, n);
        return false;
    }
    const M3 R = Pcd_[bestA] * Rdev0_ * Pcd_[bestA].t();
    const M3 Rt = R.t();
    struct G { int i; V3 X; };
    std::vector<G> good;
    for (int i = 0; i < n; i++) {
        if (!bestInl[i]) continue;
        V3 d0 = normalized(x0[i]), dk = normalized(R * xk[i]);
        V3 X;
        double par;
        if (!triangulate(V3(), d0, bestC, dk, X, par) || par < 0.6) continue;
        double u, v;
        if (!K_.proj(X, u, v)) continue;
        const Track& tr = tracks_[ids[i]];
        if (std::hypot(u - tr.pa.x, v - tr.pa.y) > 2.0) continue;
        if (!K_.proj(Rt * (X - bestC), u, v)) continue;
        if (std::hypot(u - tr.p.x, v - tr.p.y) > 2.0) continue;
        good.push_back({i, X});
    }
    if (good.size() < 25) {
        logf("проба начала: точек после проверки %d — мало", (int)good.size());
        return false;
    }
    // фокус наведён на то, что в самом центре кадра: берём глубину ближайших к центру точек
    std::vector<std::pair<double, double>> byR;
    for (const G& g : good) byR.emplace_back(std::hypot(x0[g.i].x, x0[g.i].y), g.X.z);
    std::sort(byR.begin(), byR.end());
    std::vector<double> zc;
    for (const auto& e : byR) if (e.first < 0.12 || (int)zc.size() < 8) zc.push_back(e.second);
    double med = medianOf(zc);
    double focus = (cfg_.focusM > 0.05 && cfg_.focusM < 5) ? cfg_.focusM : 0.5;
    double s = focus / med;
    V3 C = bestC * s;
    // карта
    std::vector<int> mpOf(tracks_.size(), -1);
    const std::vector<uint8_t>& rgb0 = *kfs_[0].rgb;
    const int hw = cfg_.w / 2;
    for (const G& g : good) {
        MapPt m;
        m.X = g.X * s;
        m.acc.add(V3(), x0[g.i]);
        m.acc.add(C, R * xk[g.i]);
        const Track& tr = tracks_[ids[g.i]];
        int px = std::max(0, std::min(hw - 1, (int)(tr.pa.x * 0.5f)));
        int py = std::max(0, std::min(cfg_.h / 2 - 1, (int)(tr.pa.y * 0.5f)));
        const uint8_t* c = &rgb0[((size_t)py * hw + px) * 3];
        for (int k = 0; k < 3; k++) m.rgb[k] = c[k] / 255.f;
        mpOf[ids[g.i]] = (int)mps_.size();
        mps_.push_back(m);
    }
    std::vector<Track> kept;
    for (size_t i = 0; i < tracks_.size(); i++)
        if (mpOf[i] >= 0) { Track tr = tracks_[i]; tr.mp = mpOf[i]; tr.kfA = -1; kept.push_back(tr); }
    tracks_.swap(kept);
    axis_ = bestA;
    {
        std::lock_guard<std::mutex> l(sm_);
        upW_ = Pcd_[axis_] * upDev_;
    }
    cur_.R = Rt;
    cur_.t = -(Rt * C);
    double since = std::max(0.1, (f.t - kf0T_) * 1e-9);
    vel_ = C / since * 0.5;
    volSide_ = std::max(0.25, std::min(3.0, 1.1 * focus));
    volC_ = V3(0, 0, focus + 0.2 * volSide_);
    state_ = 2;
    framesSinceKF_ = 10;
    logf("НАЧАЛО: оси %d, согласных %d из %d, точек %d, параллакс %.1f°, глубина центра %.3f → масштаб по фокусу %.3f м, сдвиг %.3f м, объём %.2f м",
         bestA, bestCnt, n, (int)good.size(), parAnalytic, med, focus, norm(C), volSide_);
    // наблюдения первого кадра — для связки
    for (const Track& tr : tracks_) if (tr.mp >= 0) kfs_[0].mpObs.emplace_back(tr.mp, tr.pa);
    traj_.emplace_back(kfs_[0].t, kfs_[0].P);
    traj_.emplace_back(f.t, cur_);
    makeKeyframe(f, pyr);
    return true;
}

double Engine::medianDepthNow() {
    std::vector<double> z;
    for (const Track& tr : tracks_)
        if (tr.mp >= 0) {
            double d = cur_.toCam(mps_[tr.mp].X).z;
            if (d > 0) z.push_back(d);
        }
    if (z.size() < 5) return cfg_.focusM > 0.05 ? cfg_.focusM : 0.5;
    return medianOf(z);
}

void Engine::trackPose(FrameData& f, const Pyr& pyr, const M3& Rc, double dt) {
    Pose pred;
    pred.R = orthonormalize(Rc.t() * cur_.R);
    V3 Cp = cur_.center() + vel_ * dt;
    pred.t = -(pred.R * Cp);
    std::vector<Obs> obs;
    std::vector<int> tid;
    for (size_t i = 0; i < tracks_.size(); i++) {
        const Track& tr = tracks_[i];
        if (tr.mp < 0 || !mps_[tr.mp].ok) continue;
        obs.push_back({mps_[tr.mp].X, tr.p.x, tr.p.y});
        tid.push_back((int)i);
    }
    auto lose = [&](const char* why, int a, int b) {
        logf("ПОТЕРЯ: %s (%d из %d)", why, a, b);
        state_ = 3;
        tracks_.clear();
        vel_ = V3();
        std::lock_guard<std::mutex> l(sm_);
        st_.lostFrames++;
    };
    if (obs.size() < 10) { lose("мало точек карты", (int)obs.size(), (int)tracks_.size()); return; }
    Pose P = pred;
    std::vector<uint8_t> inl(obs.size());
    int c0 = 0;
    for (size_t i = 0; i < obs.size(); i++) { inl[i] = reprojErr(K_, pred, obs[i]) < 3.0; c0 += inl[i]; }
    if (c0 < 0.6 * obs.size()) {
        V3 t;
        std::vector<uint8_t> inr;
        if (ransacTranslation(K_, pred.R, obs, t, inr, 3.0, 60, rng_)) { P.t = t; inl = inr; }
    }
    int n = refinePose(K_, P, obs, inl, 1.5, 2.5, 8);
    if (n < std::max(10, (int)(0.3 * obs.size()))) { lose("положение не сошлось", n, (int)obs.size()); return; }
    n = refinePose(K_, P, obs, inl, 1.5, 2.5, 3);
    std::vector<uint8_t> drop(tracks_.size(), 0);
    for (size_t k = 0; k < obs.size(); k++) if (!inl[k]) drop[tid[k]] = 1;
    std::vector<Track> kept;
    for (size_t i = 0; i < tracks_.size(); i++) if (!drop[i]) kept.push_back(tracks_[i]);
    tracks_.swap(kept);
    V3 Cn = P.center(), Co = cur_.center();
    if (dt > 0 && dt < 0.5) vel_ = vel_ * 0.5 + (Cn - Co) / dt * 0.5;
    cur_ = P;
    traj_.emplace_back(f.t, P);
    framesSinceKF_++;
    int nMap = 0;
    for (const Track& tr : tracks_) nMap += tr.mp >= 0;
    const KeyFrame& last = kfs_.back();
    double dC = norm(Cn - last.P.center());
    double dA = angleOf(P.R * last.P.R.t()) * DEG;
    double md = medianDepthNow();
    bool moved = dC > 0.025 * md || dA > 4;
    bool need = framesSinceKF_ >= 3 &&
                (nMap < 40 || dC > 0.08 * md || dA > 12 || (moved && (nMap < 0.6 * mapAtKF_ || nMap < 80 || tracks_.size() < 150)));
    if (need) makeKeyframe(f, pyr);
}

void Engine::relocalize(FrameData& f, const Pyr& pyr) {
    const KeyFrame* kb = nullptr;
    for (int i = (int)kfs_.size() - 1; i >= 0 && i >= (int)kfs_.size() - 3; i--)
        if (kfs_[i].pyr && kfs_[i].mpObs.size() >= 20) { kb = &kfs_[i]; break; }
    if (!kb) return;
    M3 Rrel = cur_.R * kb->P.R.t();
    std::vector<P2> pa, pb;
    std::vector<int> mpi;
    for (const auto& o : kb->mpObs) {
        if (!mps_[o.first].ok) continue;
        pa.push_back(o.second);
        double u, v;
        if (K_.proj(Rrel * K_.ray(o.second.x, o.second.y), u, v)) pb.push_back(P2((float)u, (float)v));
        else pb.push_back(o.second);
        mpi.push_back(o.first);
    }
    std::vector<uint8_t> ok;
    klt(*kb->pyr, pyr, pa, pb, ok, 5, 15);
    std::vector<Obs> obs;
    std::vector<int> idx;
    for (size_t i = 0; i < ok.size(); i++)
        if (ok[i]) { obs.push_back({mps_[mpi[i]].X, pb[i].x, pb[i].y}); idx.push_back((int)i); }
    {
        std::lock_guard<std::mutex> l(sm_);
        st_.lostFrames++;
    }
    if (obs.size() < 15) return;
    V3 t;
    std::vector<uint8_t> inl;
    if (!ransacTranslation(K_, cur_.R, obs, t, inl, 4.0, 150, rng_)) return;
    Pose P;
    P.R = cur_.R;
    P.t = t;
    int n = refinePose(K_, P, obs, inl, 1.5, 3.0, 10);
    if (n < 20 || n < 0.35 * obs.size()) return;
    cur_ = P;
    vel_ = V3();
    state_ = 2;
    tracks_.clear();
    for (size_t k = 0; k < obs.size(); k++) {
        if (!inl[k]) continue;
        Track tr;
        tr.p = pb[idx[k]];
        tr.mp = mpi[idx[k]];
        tracks_.push_back(tr);
    }
    logf("ВОЗВРАТ к ключевому кадру %d: согласных %d из %d", kb->id, n, (int)obs.size());
    framesSinceKF_ = 10;
    mapAtKF_ = n;
    traj_.emplace_back(f.t, cur_);
    makeKeyframe(f, pyr);
}

void Engine::makeKeyframe(FrameData& f, const Pyr& pyr) {
    KeyFrame k;
    k.id = (int)kfs_.size();
    k.t = f.t;
    k.P = cur_;
    const V3 Ck = cur_.center();
    const M3 Rwc = cur_.R.t();
    // уточнить известные точки новым лучом
    for (const Track& tr : tracks_) {
        if (tr.mp < 0) continue;
        MapPt& m = mps_[tr.mp];
        m.acc.add(Ck, Rwc * K_.ray(tr.p.x, tr.p.y)); // только счёт наблюдений; точку уточняет связка
    }
    // новые точки из кандидатов
    const int hw = cfg_.w / 2, hh = cfg_.h / 2;
    double md = medianDepthNow();
    std::vector<Track> kept;
    int born = 0;
    for (Track tr : tracks_) {
        if (tr.mp < 0 && tr.kfA >= 0 && tr.kfA < (int)kfs_.size()) {
            const KeyFrame& a = kfs_[tr.kfA];
            V3 Ca = a.P.center();
            V3 da = a.P.R.t() * K_.ray(tr.pa.x, tr.pa.y);
            V3 dk = Rwc * K_.ray(tr.p.x, tr.p.y);
            V3 X;
            double par;
            bool fr = triangulate(Ca, da, Ck, dk, X, par);
            if (fr && par >= 1.0) {
                Obs oa{X, tr.pa.x, tr.pa.y}, ok_{X, tr.p.x, tr.p.y};
                double z = cur_.toCam(X).z;
                if (reprojErr(K_, a.P, oa) < 2.0 && reprojErr(K_, cur_, ok_) < 2.0 && z > 0.02 && z < 30 * md) {
                    MapPt m;
                    m.X = X;
                    m.acc.add(Ca, da);
                    m.acc.add(Ck, dk);
                    int px = std::max(0, std::min(hw - 1, (int)(tr.p.x * 0.5f)));
                    int py = std::max(0, std::min(hh - 1, (int)(tr.p.y * 0.5f)));
                    const uint8_t* c = &f.rgbHalf[((size_t)py * hw + px) * 3];
                    for (int q = 0; q < 3; q++) m.rgb[q] = c[q] / 255.f;
                    tr.mp = (int)mps_.size();
                    mps_.push_back(m);
                    born++;
                } else if (par > 3.0) {
                    continue; // большой разнос, а не сходится — выброс
                }
            } else if (par > 3.0) {
                continue;
            }
        }
        kept.push_back(tr);
    }
    tracks_.swap(kept);
    // новые углы туда, где точек мало
    std::vector<P2> have, pts;
    for (const Track& tr : tracks_) have.push_back(tr.p);
    int want = 320 - (int)tracks_.size();
    if (want > 20) detectCorners(pyr.lv[0], pyr.gx[0], pyr.gy[0], have, want, pts);
    for (const P2& p : pts) {
        Track tr;
        tr.p = p;
        tr.kfA = k.id;
        tr.pa = p;
        tracks_.push_back(tr);
    }
    k.half = std::make_shared<const ImgF>(pyr.lv[1]);
    k.rgb = std::make_shared<std::vector<uint8_t>>(f.rgbHalf);
    k.pyr = std::make_shared<Pyr>(pyr);
    k.medDepth = medianDepthNow();
    for (const Track& tr : tracks_) if (tr.mp >= 0) k.mpObs.emplace_back(tr.mp, tr.p);
    if (!kfs_.empty()) {
        bool gap = false;
        M3 Rd = gyroBetween(kfs_.back().t, k.t, &gap);
        k.gyroOk = !gap;
        k.gyroPrev = Pcd_[axis_] * Rd * Pcd_[axis_].t();
    }
    // старым кадрам большие данные больше не нужны
    for (int i = (int)kfs_.size() - 1; i >= 0; i--) {
        int age = (int)kfs_.size() - i;
        if (age >= 2) kfs_[i].pyr.reset();
        if (age >= 40) { kfs_[i].half.reset(); kfs_[i].rgb.reset(); }
    }
    int nMap = 0;
    for (const Track& tr : tracks_) nMap += tr.mp >= 0;
    logf("ключевой %d: t=%.3f центр (%.3f %.3f %.3f) точек карты в кадре %d, новых %d, кандидатов %d, глубина %.3f",
         k.id, (f.t - kf0T_) * 1e-9, Ck.x, Ck.y, Ck.z, nMap, born, (int)pts.size(), k.medDepth);
    kfs_.push_back(std::move(k));
    framesSinceKF_ = 0;
    mapAtKF_ = nMap;
    localBA();
    dispatchDepth((int)kfs_.size() - 1);
    {
        std::lock_guard<std::mutex> l(sm_);
        int ok = 0;
        for (const MapPt& m : mps_) ok += m.ok && m.acc.n >= 2;
        st_.mapPoints = ok;
    }
}

// Связка по последним ключевым кадрам: уточняет их положения и точки, повороты держит у гироскопа.
// Два старших кадра окна закреплены — так не плывут ни начало координат, ни масштаб.
void Engine::localBA() {
    const int n = (int)kfs_.size();
    if (n < 4 || std::getenv("LF_NOBA")) return;
    const int w0 = std::max(0, n - 8);
    std::vector<Pose> poses;
    std::vector<uint8_t> fixedP;
    for (int i = w0; i < n; i++) {
        poses.push_back(kfs_[i].P);
        fixedP.push_back(i < w0 + 2 ? 1 : 0);
    }
    std::vector<int> local(mps_.size(), -1), count(mps_.size(), 0);
    for (int i = w0; i < n; i++)
        for (const auto& o : kfs_[i].mpObs) if (mps_[o.first].ok) count[o.first]++;
    std::vector<V3> pts;
    std::vector<int> global;
    std::vector<BAObs> obs;
    for (int i = w0; i < n; i++)
        for (const auto& o : kfs_[i].mpObs) {
            int g = o.first;
            if (!mps_[g].ok || count[g] < 2) continue;
            if (local[g] < 0) { local[g] = (int)pts.size(); pts.push_back(mps_[g].X); global.push_back(g); }
            obs.push_back({i - w0, local[g], o.second.x, o.second.y});
        }
    std::vector<BARot> rots;
    for (int i = w0 + 1; i < n; i++)
        if (kfs_[i].gyroOk) rots.push_back({i - 1 - w0, i - w0, kfs_[i].gyroPrev, 0.6 * M_PI / 180});
    if (pts.size() < 20) return;
    BAResult r = bundleAdjust(K_, poses, fixedP, pts, obs, rots, 6, 2.0);
    for (int i = w0; i < n; i++) kfs_[i].P = poses[i - w0];
    for (size_t q = 0; q < pts.size(); q++) {
        // точка, ушедшая за камеру или дальше разумного, — выброс
        MapPt& m = mps_[global[q]];
        V3 Xc = kfs_.back().P.toCam(pts[q]);
        if (Xc.z <= 0.01 || Xc.z > 30 * std::max(0.05, kfs_.back().medDepth)) m.ok = false;
        else m.X = pts[q];
    }
    cur_ = kfs_.back().P;
    logf("связка: кадры %d–%d, точек %d, наблюдений %d, ошибка %.2f → %.2f пкс за %d шагов", w0, n - 1, (int)pts.size(),
         (int)obs.size(), r.rms0, r.rms1, r.iters);
}

void Engine::dispatchDepth(int ki) {
    const KeyFrame& k = kfs_[ki];
    if (!k.half) return;
    Job j;
    j.kf = k.id;
    j.ref.gray = k.half;
    j.ref.K = Kh_;
    j.ref.P = k.P;
    j.rgb = k.rgb;
    j.medDepth = k.medDepth;
    j.t = k.t;
    const V3 Ck = k.P.center();
    const V3 zk = k.P.R.t() * V3(0, 0, 1);
    struct Cnd { double score; int i; };
    std::vector<Cnd> cnd;
    for (int i = ki - 1; i >= 0 && i >= ki - 40; i--) {
        const KeyFrame& o = kfs_[i];
        if (!o.half) continue;
        double ratio = norm(Ck - o.P.center()) / std::max(1e-6, k.medDepth);
        double ang = std::acos(std::max(-1.0, std::min(1.0, dot(zk, o.P.R.t() * V3(0, 0, 1))))) * DEG;
        if (ratio >= 0.03 && ratio <= 0.3 && ang < 35) cnd.push_back({std::fabs(ratio - 0.10), i});
    }
    std::sort(cnd.begin(), cnd.end(), [](const Cnd& a, const Cnd& b) { return a.score < b.score; });
    auto add = [&](int i) {
        DepthView d;
        d.gray = kfs_[i].half;
        d.K = Kh_;
        d.P = kfs_[i].P;
        j.src.push_back(d);
    };
    if (!cnd.empty()) {
        add(cnd[0].i);
        V3 c0 = kfs_[cnd[0].i].P.center();
        for (size_t q = 1; q < cnd.size(); q++)
            if (norm(kfs_[cnd[q].i].P.center() - c0) > 0.03 * k.medDepth) { add(cnd[q].i); break; }
    }
    if (j.src.empty()) return;
    if (cfg_.sync) {
        runJob(j);
    } else {
        {
            std::lock_guard<std::mutex> l(jm_);
            jobs_.push_back(std::move(j));
        }
        jcv_.notify_one();
    }
}

// ---------------------------------------------------------------- построение

void Engine::mapLoop() {
    for (;;) {
        Job j;
        {
            std::unique_lock<std::mutex> l(jm_);
            jcv_.wait(l, [&] { return mapStop_ || !jobs_.empty(); });
            if (jobs_.empty()) break;
            if (!mapStop_) while (jobs_.size() > 3) jobs_.pop_front(); // не отставать: берём свежие
            j = std::move(jobs_.front());
            jobs_.pop_front();
        }
        try {
            runJob(j);
        } catch (const std::exception& e) {
            logf("ошибка построения: %s", e.what());
        }
    }
}

void Engine::runJob(Job& j) {
    if (!volInit_) {
        vol_.init(volC_, volSide_, cfg_.volN);
        volInit_ = true;
        logf("объём: центр (%.3f %.3f %.3f), сторона %.3f м, ячейка %.1f мм", volC_.x, volC_.y, volC_.z, volSide_, vol_.vox * 1000);
    }
    const double t0 = nowMs();
    float dmin = 1e9f, dmax = 0;
    for (int c = 0; c < 8; c++) {
        V3 X = vol_.org + V3((c & 1) ? 1 : 0, (c & 2) ? 1 : 0, (c & 4) ? 1 : 0) * (vol_.vox * vol_.N);
        float z = (float)j.ref.P.toCam(X).z;
        dmin = std::min(dmin, z);
        dmax = std::max(dmax, z);
    }
    dmin = std::max({dmin, (float)(0.3 * j.medDepth), 0.03f});
    dmax = std::min(dmax, (float)(4 * j.medDepth));
    if (dmax <= dmin * 1.1f) return;
    std::vector<const DepthView*> src;
    for (auto& s : j.src) src.push_back(&s);
    ImgF depth;
    DenseStats ds;
    DenseParams prm;
    prm.threads = cfg_.threads;
    bool ok = computeDepth(j.ref, src, dmin, dmax, prm, depth, ds);
    const double t1 = nowMs();
    if (ok && ds.valid > 200) {
        float trunc = std::max(4 * vol_.vox, 0.015f * (float)j.medDepth);
        vol_.integrate(depth, *j.rgb, j.ref.K, j.ref.P, trunc, cfg_.threads);
        depthMaps_++;
    }
    const double t2 = nowMs();
    logf("глубина кадра %d: опор %d, диапазон %.3f–%.3f м, верных точек %d (отброшено проверкой %d), %.0f мс (сравнение %.0f, сглаживание %.0f), сшивание %.0f мс",
         j.kf, (int)src.size(), dmin, dmax, ds.valid, ds.rejected, t1 - t0, ds.msCost, ds.msSgm, t2 - t1);
    if (cfg_.saveKF && !cfg_.workDir.empty()) {
        char name[256];
        const int w = depth.w, h = depth.h;
        std::snprintf(name, sizeof name, "%s/kf/kf_%04d.ppm", cfg_.workDir.c_str(), j.kf);
        if (FILE* fp = std::fopen(name, "wb")) {
            std::fprintf(fp, "P6\n%d %d\n255\n", w, h);
            std::fwrite(j.rgb->data(), 1, (size_t)w * h * 3, fp);
            std::fclose(fp);
        }
        std::snprintf(name, sizeof name, "%s/kf/kf_%04d_depth_mm.pgm", cfg_.workDir.c_str(), j.kf);
        if (FILE* fp = std::fopen(name, "wb")) {
            std::fprintf(fp, "P5\n%d %d\n65535\n", w, h);
            std::vector<uint8_t> b((size_t)w * h * 2);
            for (int i = 0; i < w * h; i++) {
                int mm = (int)std::lround(depth.d[i] * 1000);
                mm = std::max(0, std::min(65535, mm));
                b[i * 2] = (uint8_t)(mm >> 8);
                b[i * 2 + 1] = (uint8_t)(mm & 255);
            }
            std::fwrite(b.data(), 1, b.size(), fp);
            std::fclose(fp);
        }
        std::string csv = cfg_.workDir + "/kf/keyframes.csv";
        bool fresh = false;
        { struct stat sb; fresh = stat(csv.c_str(), &sb) != 0; }
        if (FILE* fp = std::fopen(csv.c_str(), "a")) {
            if (fresh) std::fprintf(fp, "id,t_ns,fx,fy,cx,cy,r00,r01,r02,r10,r11,r12,r20,r21,r22,t0,t1,t2,depth_px,depth_ms\n");
            const Pose& P = j.ref.P;
            const Cam& K = j.ref.K;
            std::fprintf(fp, "%d,%lld,%.4f,%.4f,%.4f,%.4f", j.kf, (long long)j.t, K.fx, K.fy, K.cx, K.cy);
            for (int q = 0; q < 9; q++) std::fprintf(fp, ",%.8f", P.R.m[q]);
            std::fprintf(fp, ",%.6f,%.6f,%.6f,%d,%.0f\n", P.t.x, P.t.y, P.t.z, ds.valid, t1 - t0);
            std::fclose(fp);
        }
    }
    {
        std::lock_guard<std::mutex> l(sm_);
        st_.msDepth = t1 - t0;
        st_.msFuse = t2 - t1;
        st_.depthMaps = depthMaps_;
    }
    sinceMesh_++;
    if (sinceMesh_ >= 2 || nowMs() - lastMeshMs_ > 1500) publishMesh(3);
}

void Engine::publishMesh(int minW) {
    if (!volInit_) return;
    const double t0 = nowMs();
    Mesh m;
    vol_.extract(m, minW);
    removeSmallPieces(m, 300, 0.03);
    const double ms = nowMs() - t0;
    lastMeshMs_ = nowMs();
    sinceMesh_ = 0;
    int nv = m.nv(), nf = m.nf();
    {
        std::lock_guard<std::mutex> l(mm_);
        mesh_ = std::move(m);
        meshVer_++;
    }
    std::lock_guard<std::mutex> l(sm_);
    st_.verts = nv;
    st_.tris = nf;
    st_.msMesh = ms;
    st_.meshVersion = meshVer_;
}

// ---------------------------------------------------------------- для экрана и сохранения

Status Engine::status() {
    std::lock_guard<std::mutex> l(sm_);
    Status s = st_;
    s.depthMaps = depthMaps_;
    return s;
}

bool Engine::pose(double R[9], double t[3]) {
    std::lock_guard<std::mutex> l(sm_);
    for (int i = 0; i < 9; i++) R[i] = shownPose_.R.m[i];
    t[0] = shownPose_.t.x; t[1] = shownPose_.t.y; t[2] = shownPose_.t.z;
    return poseOk_;
}

void Engine::trackPoints(std::vector<float>& out) {
    std::lock_guard<std::mutex> l(sm_);
    out = shownTracks_;
}

int Engine::meshCopy(int known, std::vector<float>& v, std::vector<uint32_t>& f) {
    std::lock_guard<std::mutex> l(mm_);
    if (meshVer_ == known) return known;
    v = mesh_.v;
    f = mesh_.f;
    return meshVer_;
}

void Engine::volume(double out[4]) {
    std::lock_guard<std::mutex> l(sm_);
    out[0] = volC_.x; out[1] = volC_.y; out[2] = volC_.z; out[3] = volSide_;
}

void Engine::upWorld(double out[3]) {
    std::lock_guard<std::mutex> l(sm_);
    out[0] = upW_.x; out[1] = upW_.y; out[2] = upW_.z;
}

void Engine::mapPointsCopy(std::vector<float>& p) {
    p.clear();
    for (const MapPt& m : mps_) {
        if (!m.ok || m.acc.n < 2) continue;
        float v[6] = {(float)m.X.x, (float)m.X.y, (float)m.X.z, m.rgb[0], m.rgb[1], m.rgb[2]};
        p.insert(p.end(), v, v + 6);
    }
}

std::string Engine::finish() {
    if (!finished_) {
        if (!cfg_.sync) {
            { std::lock_guard<std::mutex> l(fm_); stop_ = true; }
            fcv_.notify_all();
            if (trk_.joinable()) trk_.join();
            {
                std::lock_guard<std::mutex> l(jm_);
                mapStop_ = true;
                while (jobs_.size() > 6) jobs_.pop_front();
            }
            jcv_.notify_all();
            if (map_.joinable()) map_.join();
        }
        finished_ = true;
        publishMesh(depthMaps_ >= 6 ? 3 : 1);
        // проверка осей гироскопа по готовой съёмке: повороты между ключевыми кадрами по картинке и по гироскопу
        std::vector<double> err[4];
        const M3 Pa = Pcd_[axis_];
        for (size_t i = 1; i < kfs_.size(); i++) {
            if (!kfs_[i].gyroOk) continue;
            M3 Rv = kfs_[i - 1].P.R * kfs_[i].P.R.t();
            if (angleOf(Rv) < 1.5 * M_PI / 180) continue;
            M3 Rd = Pa.t() * kfs_[i].gyroPrev * Pa;
            for (int a = 0; a < 4; a++) err[a].push_back(angleOf(Rv.t() * (Pcd_[a] * Rd * Pcd_[a].t())) * DEG);
        }
        if (!err[0].empty())
            logf("проверка осей гироскопа (расхождение с картинкой, медиана): 0° %.2f, 90° %.2f, 180° %.2f, 270° %.2f — взяты %d°",
                 medianOf(err[0]), medianOf(err[1]), medianOf(err[2]), medianOf(err[3]), axis_ * 90);
    }
    Status s = status();
    std::string saved;
    if (!cfg_.workDir.empty()) {
        Mesh m;
        { std::lock_guard<std::mutex> l(mm_); m = mesh_; }
        if (m.nf() > 0 && writePlyMesh(m, cfg_.workDir + "/live_model.ply")) saved += " live_model.ply";
        std::vector<float> pts;
        mapPointsCopy(pts);
        if (!pts.empty() && writePlyPoints(pts, cfg_.workDir + "/live_points.ply")) saved += " live_points.ply";
        if (FILE* fp = std::fopen((cfg_.workDir + "/trajectory.csv").c_str(), "w")) {
            std::fprintf(fp, "t_ns,cx,cy,cz,r00,r01,r02,r10,r11,r12,r20,r21,r22\n");
            for (const auto& e : traj_) {
                V3 C = e.second.center();
                std::fprintf(fp, "%lld,%.5f,%.5f,%.5f", (long long)e.first, C.x, C.y, C.z);
                for (int q = 0; q < 9; q++) std::fprintf(fp, ",%.6f", e.second.R.m[q]);
                std::fprintf(fp, "\n");
            }
            std::fclose(fp);
            saved += " trajectory.csv";
        }
    }
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "кадров %d (пропущено %d), ключевых %d, карт глубины %d, точек карты %d, вершин %d, треугольников %d, потерь %d",
                  s.frames, s.dropped, s.kfs, s.depthMaps, s.mapPoints, s.verts, s.tris, s.lostFrames);
    logf("ИТОГ: %s; файлы:%s", buf, saved.c_str());
    return std::string(buf);
}

} // namespace lf
