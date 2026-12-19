#include "lf_engine.h"
#include "lf_align.h"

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
    alignParamsFromEnv(alignPrm_);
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
    if (const char* e = std::getenv("LF_DRIFT")) driftTest_ = std::atof(e);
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

double Engine::gyroRate(int64_t t) {
    std::lock_guard<std::mutex> l(gm_);
    double best = 1e18, r = 0;
    for (const auto& e : g_) {
        double d = std::fabs((double)(e.first - t));
        if (d < best) { best = d; r = norm(e.second); }
    }
    return best < 50e6 ? r : 0;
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
    fd->u.assign((size_t)hw * hh, 128);
    fd->v.assign((size_t)hw * hh, 128);
    for (int y = 0; y < hh; y++)
        for (int x = 0; x < hw; x++) {
            const uint8_t* y0 = Y + (size_t)(2 * y) * ys + 2 * x;
            float yy = 0.25f * (y0[0] + y0[1] + y0[ys] + y0[ys + 1]);
            uint8_t ub = U ? U[(size_t)y * uvs + (size_t)x * uvps] : 128, vb = V ? V[(size_t)y * uvs + (size_t)x * uvps] : 128;
            fd->u[(size_t)y * hw + x] = ub;
            fd->v[(size_t)y * hw + x] = vb;
            float u = (float)ub - 128.f, v = (float)vb - 128.f;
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
    resolveAnchors();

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
    {
        const int w = cfg_.w, h = cfg_.h, hw = w / 2;
        auto full = std::make_shared<std::vector<uint8_t>>((size_t)w * h * 3);
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) {
                float yy = f.gray.at(x, y);
                size_t ci = (size_t)(y / 2) * hw + x / 2;
                float u = (float)f.u[ci] - 128.f, v = (float)f.v[ci] - 128.f;
                float rr = yy + 1.402f * v, gg = yy - 0.344f * u - 0.714f * v, bb = yy + 1.772f * u;
                uint8_t* o = &(*full)[((size_t)y * w + x) * 3];
                o[0] = (uint8_t)std::max(0.f, std::min(255.f, rr));
                o[1] = (uint8_t)std::max(0.f, std::min(255.f, gg));
                o[2] = (uint8_t)std::max(0.f, std::min(255.f, bb));
            }
        k.rgbFull = full;
    }
    k.blurPx = gyroRate(f.t) * cfg_.expNs * 1e-9 * K_.fx;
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
        if (age >= 2) kfs_[i].rgbFull.reset(); // полный цвет нужен только своему заданию на глубину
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
    j.rgbFull = k.rgbFull;
    j.blurPx = k.blurPx;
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
    if (driftTest_ > 0) {
        Sim3 D = driftAt(k.t);
        j.ref.P = D.mapPose(j.ref.P);
        for (DepthView& d : j.src) d.P = D.mapPose(d.P);
    }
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
            jcv_.wait(l, [&] {
                std::lock_guard<std::mutex> la(am_);
                return mapStop_ || !jobs_.empty() || anchorsDirty_;
            });
            bool dirty;
            {
                std::lock_guard<std::mutex> la(am_);
                dirty = anchorsDirty_;
            }
            if (dirty) {
                l.unlock();
                try {
                    if (rebuildAnchors()) { refuse(); publishMesh(1.5f); }
                } catch (const std::exception& e) {
                    logf("ошибка якорей: %s", e.what());
                }
                continue;
            }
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
        float z = (float)j.ref.P.toCam(corr_.inv(X)).z; // угол куба — в системе слежения
        dmin = std::min(dmin, z);
        dmax = std::max(dmax, z);
    }
    dmin = std::max({dmin, (float)(0.3 * j.medDepth), 0.03f});
    dmax = std::min(dmax, (float)(4 * j.medDepth));
    if (dmax <= dmin * 1.1f) return;
    std::vector<const DepthView*> src;
    for (auto& s : j.src) src.push_back(&s);
    ImgF depth, conf;
    DenseStats ds;
    DenseParams prm;
    prm.threads = cfg_.threads;
    bool ok = computeDepth(j.ref, src, dmin, dmax, prm, depth, conf, ds);
    // Вес взгляда для каждой точки: уверенность совпадения × прямота взгляда на поверхность × близость × резкость
    const float wBlur = 1.f / (1.f + (float)(j.blurPx * j.blurPx) / 2.25f);
    double wMean = 0;
    int wN = 0;
    ImgF wimg;
    wimg.alloc(depth.w, depth.h);
    if (ok) {
        const Cam& K = j.ref.K;
        for (int y = 1; y < depth.h - 1; y++)
            for (int x = 1; x < depth.w - 1; x++) {
                float z = depth.at(x, y);
                if (z <= 0) continue;
                float zr = depth.at(x + 1, y), zl = depth.at(x - 1, y), zd = depth.at(x, y + 1), zu = depth.at(x, y - 1);
                V3 c = K.ray(x, y) * z;
                V3 dx = zr > 0 ? K.ray(x + 1, y) * zr - c : (zl > 0 ? c - K.ray(x - 1, y) * zl : V3());
                V3 dy = zd > 0 ? K.ray(x, y + 1) * zd - c : (zu > 0 ? c - K.ray(x, y - 1) * zu : V3());
                V3 n = cross(dx, dy);
                double nn = norm(n);
                float cosA = nn > 1e-12 ? (float)std::fabs(dot(n, c) / (nn * norm(c))) : 0.5f;
                float wAng = std::max(0.f, std::min(1.f, (cosA - 0.15f) / 0.85f));
                float rel = (float)(j.medDepth / z);
                float wDist = std::min(2.f, rel * rel);
                float wv = conf.at(x, y) * wAng * wDist * wBlur;
                wimg.d[(size_t)y * depth.w + x] = wv;
                if (wv > 0) { wMean += wv; wN++; }
            }
    }
    const double t1 = nowMs();
    char alignNote[320] = "";
    char supNote[96] = "";
    Sim3 TiUsed;            // с какой поправкой карта вплавлена (для записи кадров)
    int alignState = -1;    // −1 — не прикладывалась, 0 — не приложилась, 1 — приложилась
    bool fusedNow = false;
    if (ok && ds.valid > 200) {
        // Сначала приложить карту к уже построенной модели (поправка дрейфа слежения: сдвиг, поворот, масштаб),
        // потом вплавлять. Иначе на втором круге уплывшие карты разрушают то, что уже построено.
        Sim3 Ti = corr_;   // поправка, с которой вплавится эта карта
        if (depthMaps_ >= 4 && !std::getenv("LF_NOALIGN")) {
            Sim3 T = corr_;
            if (oldAlign_) {
                double e0 = 0, e1 = 0;
                int used = 0;
                if (alignToModel(depth, j.ref.K, j.ref.P, T, &e0, &e1, &used)) {
                    if (alignApply_) {
                        corr_ = T;
                        Ti = T;
                    }
                    aligned_++;
                    std::snprintf(alignNote, sizeof alignNote, "; к модели: %.1f → %.1f мм по %d точкам, масштаб ×%.3f", e0 * 1000,
                                  e1 * 1000, used, corr_.s);
                } else {
                    alignRejected_++;
                    std::snprintf(alignNote, sizeof alignNote, "; к модели не приложилась (%d точек, %.1f → %.1f мм)", used, e0 * 1000,
                                  e1 * 1000);
                }
            } else {
                // модель «фотографируется» лучами с ожидаемого места, каждая точка карты — к точке модели под ней
                AlignStats as;
                AlignParams prm = alignPrm_;
                if (prm.minWRel > 0 && wTypN_ > 0) prm.minW = (float)std::max(0.02, prm.minWRel * wTypSum_ / wTypN_);
                Cam Kd = j.ref.K;
                Kd.w = depth.w;
                Kd.h = depth.h;
                if (alignProjective(vol_, depth, Kd, j.ref.P, T, prm, as, cfg_.threads)) {
                    alignState = 1;   // сошлась (с 0.27 — только измерена, если подгонка не применяется)
                    aligned_++;
                    if (alignApply_) {
                        Ti = T;
                        corr_ = blendToward(corr_, T, prm.drift, T.apply(as.pc));
                        std::snprintf(alignNote, sizeof alignNote,
                                      "; к модели: %.1f → %.1f мм по %d парам, шаг %.0f мм %.1f° ×%.3f, масштаб ×%.3f", as.rms0 * 1000,
                                      as.rms1 * 1000, as.pairs, as.moveMm, as.rotDeg, as.scale, Ti.s);
                    } else {
                        std::snprintf(alignNote, sizeof alignNote,
                                      "; к модели (только мера): %.1f → %.1f мм по %d парам, шаг %.0f мм %.1f° ×%.3f", as.rms0 * 1000,
                                      as.rms1 * 1000, as.pairs, as.moveMm, as.rotDeg, as.scale);
                    }
                } else {
                    alignState = 0;
                    alignRejected_++;
                    std::snprintf(alignNote, sizeof alignNote, "; к модели не приложилась (%s; пар %d из %d, %.1f → %.1f мм; поправка ×%.3f)",
                                  as.why, as.pairs, as.pts, as.rms0 * 1000, as.rms1 * 1000, corr_.s);
                }
            }
        }
        // Фильтр согласия по прошлым картам (0.27, Г-13): вплавляется отфильтрованная карта, в разбор пишется исходная.
        // Соседи — в системе и масштабе слежения, как и сама карта (подгонка с 0.27 не применяется).
        ImgF depthF;
        if (supportTol_ > 0) {
            Cam Kd = j.ref.K;
            Kd.w = depth.w;
            Kd.h = depth.h;
            std::vector<SupportMap> nb;
            for (int back : {1, 2, 3, 4, 6, 8, 10, 12})
                if ((int)supportPast_.size() >= back) {
                    const SupportPast& sp = supportPast_[supportPast_.size() - back];
                    nb.push_back({&sp.d, sp.K, sp.P});
                }
            SupportStats sst;
            supportFilter(depth, Kd, j.ref.P, nb, supportTol_, 2, depthF, sst, cfg_.threads);
            supportPts_ += sst.points;
            supportKept_ += sst.kept;
            std::snprintf(supNote, sizeof supNote, "; согласие: оставлено %d из %d", sst.kept, sst.points);
            supportPast_.push_back({depth, Kd, j.ref.P});
            if (supportPast_.size() > 12) supportPast_.pop_front();
        } else {
            depthF = depth;
        }
        const size_t kfBytes = depth.d.size() * 3 + (j.rgb ? j.rgb->size() : 0) + 256;
        if (cfg_.anchors && !refuseOff_ && fusedBytes_ + kfBytes > (size_t)300 << 20) {
            refuseOff_ = true;
            fused_.clear();
            fused_.shrink_to_fit();
            fusedBytes_ = 0;
            logf("якоря: хранить карты для повторного вплавления больше негде (300 МБ) — дальше без поправки по снимкам");
        }
        if (cfg_.anchors && !refuseOff_) {   // запомнить, что вплавляем (в масштабе слежения) — для повторного вплавления по якорям
            fusedBytes_ += kfBytes;
            FusedKF fk;
            fk.t = j.t;
            fk.P = j.ref.P;
            fk.K = j.ref.K;
            fk.w = depth.w;
            fk.h = depth.h;
            fk.d.resize(depth.d.size());
            fk.wt.resize(depth.d.size());
            for (size_t q = 0; q < depth.d.size(); q++) {
                fk.d[q] = (uint16_t)std::min(65535.f, std::max(0.f, depthF.d[q] * 10000.f + 0.5f));   // после фильтра согласия
                fk.wt[q] = (uint8_t)std::min(255.f, wimg.d[q] * 100.f + 0.5f);
            }
            fk.rgb = j.rgb;
            fk.F = Ti;
            fused_.push_back(std::move(fk));
        }
        TiUsed = Ti;
        fusedNow = true;
        Pose Pm = Ti.mapPose(j.ref.P);
        if (Ti.s != 1.0) for (float& d : depthF.d) d *= (float)Ti.s;
        Cam Kc = K_;
        vol_.integrate(depthF, wimg, j.ref.K, Pm, *j.rgbFull, Kc, cfg_.threads);
        depthMaps_++;
        if (wN) { wTypSum_ += wMean / wN; wTypN_++; }
        std::lock_guard<std::mutex> l(sm_);
        corrShown_ = corr_;
    }
    const double t2 = nowMs();
    logf("глубина кадра %d: опор %d, диапазон %.3f–%.3f м, верных точек %d (отброшено проверкой %d), %.0f мс (сравнение %.0f, сглаживание %.0f), сшивание %.0f мс%s%s",
         j.kf, (int)src.size(), dmin, dmax, ds.valid, ds.rejected, t1 - t0, ds.msCost, ds.msSgm, t2 - t1, alignNote, supNote);
    logf("   вес взгляда: средний %.2f, смаз %.1f пкс (резкость %.2f)", wN ? wMean / wN : 0.0, j.blurPx, wBlur);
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
            // глубина — как посчитана (в масштабе слежения): без масштаба поправки и без фильтра согласия
            // (с 0.27 масштаб поправки умножается на копию карты для вплавления, исходная не меняется)
            const double unS = 1.0;
            for (int i = 0; i < w * h; i++) {
                int mm = (int)std::lround(depth.d[i] * unS * 1000);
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
            if (fresh)
                std::fprintf(fp, "id,t_ns,fx,fy,cx,cy,r00,r01,r02,r10,r11,r12,r20,r21,r22,t0,t1,t2,depth_px,depth_ms,"
                                 "ti_s,ti_r00,ti_r01,ti_r02,ti_r10,ti_r11,ti_r12,ti_r20,ti_r21,ti_r22,ti_t0,ti_t1,ti_t2,drift_s,aligned\n");
            const Pose& P = j.ref.P;
            const Cam& K = j.ref.K;
            std::fprintf(fp, "%d,%lld,%.4f,%.4f,%.4f,%.4f", j.kf, (long long)j.t, K.fx, K.fy, K.cx, K.cy);
            for (int q = 0; q < 9; q++) std::fprintf(fp, ",%.8f", P.R.m[q]);
            std::fprintf(fp, ",%.6f,%.6f,%.6f,%d,%.0f", P.t.x, P.t.y, P.t.z, ds.valid, t1 - t0);
            // поправка, с которой карта вплавлена (слежение → модель), масштаб сглаженной поправки дрейфа, приложилась ли
            std::fprintf(fp, ",%.6f", TiUsed.s);
            for (int q = 0; q < 9; q++) std::fprintf(fp, ",%.8f", TiUsed.R.m[q]);
            std::fprintf(fp, ",%.6f,%.6f,%.6f,%.6f,%d\n", TiUsed.t.x, TiUsed.t.y, TiUsed.t.z, corr_.s, fusedNow ? alignState : -2);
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
    if (sinceMesh_ >= 2 || nowMs() - lastMeshMs_ > 1500) publishMesh(1.5f);
}

// Приложить карту глубины к модели: найти подобие T, при котором её точки ложатся на нулевой уровень объёма.
// Гаусс–Ньютон по 7 числам (поворот, сдвиг, логарифм масштаба), с ослаблением выбросов.
bool Engine::alignToModel(const ImgF& depth, const Cam& K, const Pose& P, Sim3& T, double* before, double* after, int* used) {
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
    const double tr = vol_.trunc, hub = 0.3 * tr;
    auto eval = [&](const Sim3& S, int& n) {
        double e = 0;
        n = 0;
        for (const V3& p : pts) {
            float f;
            V3 g;
            if (!vol_.sample(S.apply(p), f, g, 2.f) || std::fabs(f) > 0.9f) continue;
            e += std::fabs(f) * tr;
            n++;
        }
        return n ? e / n : 1e9;
    };
    int n0;
    *before = eval(T, n0);
    if (n0 < 300 || n0 < 0.2 * pts.size()) { *used = n0; *after = *before; return false; }
    // Зона нечувствительности: если карта и так ложится на модель в пределах шума глубины — не трогаем.
    // Иначе поправка гоняется за шумом и сама начинает уплывать (проверено на нарисованной сцене).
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
            if (!vol_.sample(q, f, gr, 2.f) || std::fabs(f) > 0.9f) continue;
            double r = f * tr;
            V3 G = gr * tr;  // наклон расстояния (м на м)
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
        // мягкая привязка к прежней поправке: за один кадр ожидаем не больше ~0.5°, 5 мм, 1% масштаба
        {
            const double sd2 = 0.002 * 0.002;
            const double sig[7] = {0.5 * M_PI / 180, 0.5 * M_PI / 180, 0.5 * M_PI / 180, 0.005, 0.005, 0.005, 0.01};
            Sim3 D;  // накопленный шаг от T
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
        // решение 7×7 (Холецкий на месте)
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
    // не больше разумного скачка за один кадр и только если стало лучше
    double dAng = angleOf(S.R * T.R.t()) * DEG;
    double dSc = std::fabs(std::log(S.s / T.s));
    double dTr = norm(S.t - T.t);
    if (*after >= 0.85 * *before || n1 < 0.8 * n0 || dAng > 4 || dSc > 0.08 || dTr > 0.03) return false;
    T = S;
    return true;
}

void Engine::publishMesh(float minW) {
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
    Pose P = corrShown_.mapPose(shownPose_); // в системе модели: окно показывает её с того же места
    for (int i = 0; i < 9; i++) R[i] = P.R.m[i];
    t[0] = P.t.x; t[1] = P.t.y; t[2] = P.t.z;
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
        V3 X = corrShown_.apply(m.X);
        float v[6] = {(float)X.x, (float)X.y, (float)X.z, m.rgb[0], m.rgb[1], m.rgb[2]};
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
        bool dirty;
        {
            std::lock_guard<std::mutex> la(am_);
            dirty = anchorsDirty_;
        }
        if (dirty && rebuildAnchors()) refuse();
        publishMesh(depthMaps_ >= 6 ? 1.5f : 0.5f);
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
        {
            V3 up;
            { std::lock_guard<std::mutex> l(sm_); up = upW_; }
            logf("верх мира: %.4f %.4f %.4f (система слежения; для уточнения после съёмки)", up.x, up.y, up.z);
        }
    }
    Status s = status();
    std::string saved;
    if (!cfg_.workDir.empty()) {
        Mesh m;
        { std::lock_guard<std::mutex> l(mm_); m = mesh_; }
        // для просмотра в приложении: где «верх» и куб модели (в системе модели)
        char cm[200];
        {
            std::lock_guard<std::mutex> l(sm_);
            V3 up = corr_.R * upW_;
            std::snprintf(cm, sizeof cm, "scan3d up %.4f %.4f %.4f\ncomment scan3d box %.4f %.4f %.4f %.4f", up.x, up.y, up.z, volC_.x,
                          volC_.y, volC_.z, volSide_);
        }
        if (m.nf() > 0 && writePlyMesh(m, cfg_.workDir + "/live_model.ply", cm)) saved += " live_model.ply";
        // точки слежения — для разбора: они в системе слежения, с последней поправкой (раньше снятые с ней не совпадают)
        std::vector<float> pts;
        mapPointsCopy(pts);
        if (!pts.empty() && writePlyPoints(pts, cfg_.workDir + "/track_points.ply")) saved += " track_points.ply";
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
    if (alignApply_)
        logf("поправка дрейфа к концу: масштаб ×%.3f, поворот %.2f°, сдвиг %.1f мм; приложено карт %d, не приложилось %d",
             corr_.s, angleOf(corr_.R) * DEG, norm(corr_.t) * 1000, aligned_, alignRejected_);
    else
        logf("подгонка к модели только измерялась (с 0.27 не применяется): сошлась бы у %d карт, не сошлась у %d",
             aligned_, alignRejected_);
    if (supportPts_ > 0)
        logf("фильтр согласия: оставлено %.0f%% точек карт (допуск %.1f%% глубины, нужно 2 согласных соседа)",
             100.0 * supportKept_ / supportPts_, supportTol_ * 100);
    return std::string(buf);
}

// ---------------------------------------------------------------- снимки-якоря

// Искусственный дрейф для проверки — как у настоящего слежения: ошибка копится по пути. Каждый шаг камеры
// растягивается и поворачивается на текущий «уплывший» масштаб и поворот, плюс медленный снос; поворот и масштаб
// меняются вокруг текущего положения камеры, а не вокруг начала (иначе стоящая камера «ехала» бы сама).
Sim3 Engine::driftAt(int64_t t) const {
    Sim3 D;
    if (driftTest_ <= 0 || traj_.empty()) return D;
    if (driftTraj_.size() > traj_.size() || (!driftTraj_.empty() && driftTraj_.front().first != traj_.front().first))
        driftTraj_.clear();
    auto sAt = [&](int64_t tn) { double tt = std::max(0.0, (tn - kf0T_) * 1e-9); return 1 + driftTest_ * tt; };
    auto rAt = [&](int64_t tn) { double tt = std::max(0.0, (tn - kf0T_) * 1e-9); return expSO3(V3(0.3, 1, 0.2) * (driftTest_ * tt * 0.15)); };
    const V3 vel = V3(0.004, -0.002, 0.003) * (driftTest_ * 10); // снос, м/с
    for (size_t k = driftTraj_.size(); k < traj_.size(); k++) {
        const int64_t tk = traj_[k].first;
        const V3 Ck = traj_[k].second.center();
        V3 Cd = Ck;
        if (k > 0) {
            const int64_t tp = traj_[k - 1].first;
            const V3 Cp = traj_[k - 1].second.center();
            const Sim3& Dp = driftTraj_[k - 1].second;
            const int64_t tm = (tp + tk) / 2;
            Cd = Dp.apply(Cp) + rAt(tm) * (Ck - Cp) * sAt(tm) + vel * ((tk - tp) * 1e-9);
        }
        Sim3 Dk;
        Dk.s = sAt(tk);
        Dk.R = rAt(tk);
        Dk.t = Cd - Dk.R * Ck * Dk.s;
        driftTraj_.emplace_back(tk, Dk);
    }
    auto it = std::lower_bound(driftTraj_.begin(), driftTraj_.end(), t,
                               [](const std::pair<int64_t, Sim3>& e, int64_t v) { return e.first < v; });
    if (it == driftTraj_.end()) return driftTraj_.back().second;
    if (it != driftTraj_.begin() && (t - (it - 1)->first) < (it->first - t)) --it;
    return it->second;
}

void Engine::anchorPhoto(int id, int64_t t) {
    if (!cfg_.anchors) return;
    std::lock_guard<std::mutex> l(am_);
    anchorReq_.emplace_back(id, t);
}

void Engine::setAnchorPoses(const std::vector<int>& ids, const std::vector<double>& R9, const std::vector<double>& C3) {
    {
        std::lock_guard<std::mutex> l(am_);
        for (size_t i = 0; i < ids.size(); i++) {
            Anchor& a = anchors_[ids[i]];
            for (int q = 0; q < 9; q++) a.Rsfm.m[q] = R9[i * 9 + q];
            a.Csfm = V3(C3[i * 3], C3[i * 3 + 1], C3[i * 3 + 2]);
            a.sfmOk = true;
        }
        // снимки, которых нет в новом расчёте, больше не якоря
        for (auto& e : anchors_)
            if (std::find(ids.begin(), ids.end(), e.first) == ids.end()) e.second.sfmOk = false;
        anchorsDirty_ = true;
    }
    if (cfg_.sync) {
        if (rebuildAnchors()) { refuse(); publishMesh(1.5f); }
    } else {
        jcv_.notify_all();
    }
}

bool Engine::poseAt(int64_t t, Pose& P) const {
    if (traj_.empty() || t < traj_.front().first - 100000000LL || t > traj_.back().first) return false;
    auto it = std::lower_bound(traj_.begin(), traj_.end(), t,
                               [](const std::pair<int64_t, Pose>& e, int64_t v) { return e.first < v; });
    if (it == traj_.begin()) { P = it->second; return std::llabs(it->first - t) < 100000000LL; }
    auto a = it - 1;
    if (it == traj_.end()) { P = a->second; return std::llabs(a->first - t) < 100000000LL; }
    if (it->first - a->first > 300000000LL) return false; // разрыв в слежении
    double al = (double)(t - a->first) / std::max<int64_t>(1, it->first - a->first);
    V3 Ca = a->second.center(), Cb = it->second.center();
    M3 Ra = a->second.R, Rb = it->second.R;
    P.R = orthonormalize(Ra * expSO3(logSO3(Ra.t() * Rb) * al));
    P.t = -(P.R * (Ca * (1 - al) + Cb * al));
    return true;
}

void Engine::resolveAnchors() {
    std::lock_guard<std::mutex> l(am_);
    if (anchorReq_.empty() || traj_.empty()) return;
    std::vector<std::pair<int, int64_t>> rest;
    for (const auto& r : anchorReq_) {
        if (r.second > traj_.back().first) { rest.push_back(r); continue; } // кадры ещё не дошли
        Anchor& a = anchors_[r.first];
        a.t = r.second;
        Pose P;
        a.trkOk = poseAt(r.second, P);
        if (a.trkOk) a.trk = driftTest_ > 0 ? driftAt(r.second).mapPose(P) : P;
        logf("снимок-якорь %d: положение по слежению %s", r.first, a.trkOk ? "есть" : "нет (слежения не было)");
    }
    anchorReq_.swap(rest);
}

// Поправки по якорям — дополняющий фильтр. Приложение к модели (по глубине) точно на коротком отрезке, но по
// большому кругу его ошибка копится. Якоря (положения снимков по их общему расчёту) не копят ошибку, но каждый
// по отдельности шумнее. Поэтому: у каждого якоря смотрим, насколько «модель по якорю» расходится с «моделью как
// построена», сглаживаем это расхождение по времени (берём из якорей медленную часть) и прикладываем ко всем
// вплавленным картам. Быстрая, местная часть остаётся от приложения к модели.
bool Engine::fusedAt(int64_t t, Sim3& F) const {
    if (fused_.empty()) return false;
    auto it = std::lower_bound(fused_.begin(), fused_.end(), t, [](const FusedKF& e, int64_t v) { return e.t < v; });
    const int64_t lim = 700000000LL; // 0.7 с — дальше карты нет, якорь не с чем сравнить
    if (it == fused_.begin()) { if (it->t - t > lim) return false; F = it->F; return true; }
    if (it == fused_.end()) { if (t - fused_.back().t > lim) return false; F = fused_.back().F; return true; }
    auto pr = it - 1;
    if (it->t - pr->t > 2 * lim) return false;
    double al = (double)(t - pr->t) / std::max<int64_t>(1, it->t - pr->t);
    F = lerpSim3(pr->F, it->F, al);
    return true;
}

bool Engine::rebuildAnchors() {
    std::vector<std::pair<int64_t, Anchor>> av;
    {
        std::lock_guard<std::mutex> l(am_);
        anchorsDirty_ = false;
        for (const auto& e : anchors_)
            if (e.second.trkOk && e.second.sfmOk) av.emplace_back(e.second.t, e.second);
    }
    if (refuseOff_) return false;
    std::sort(av.begin(), av.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    // только якоря, у которых рядом есть вплавленная карта: с ними сравниваем
    std::vector<Sim3> Fa;
    {
        std::vector<std::pair<int64_t, Anchor>> keep;
        for (auto& e : av) {
            Sim3 F;
            if (fusedAt(e.first, F)) { keep.push_back(e); Fa.push_back(F); }
        }
        av.swap(keep);
    }
    const int n = (int)av.size();
    if (n < 3) { logf("якоря: пригодных %d — мало (нужно 3)", n); return false; }
    // Система снимков → система модели: по всем якорям сразу, к их положениям в модели, как она построена.
    // Тогда расхождения — это только несогласие, а не перенос модели целиком.
    std::vector<V3> cs, cm;
    for (int i = 0; i < n; i++) { cs.push_back(av[i].second.Csfm); cm.push_back(Fa[i].apply(av[i].second.trk.center())); }
    Sim3 G;
    if (!fitSim3(cs, cm, G)) { logf("якоря: положения снимков не сопоставились"); return false; }
    // повороты по снимкам и по модели должны совпасть (гироскоп держит поворот) — иначе расчёт снимков ошибся
    std::vector<double> rotErr;
    for (int i = 0; i < n; i++) {
        M3 Rws = av[i].second.Rsfm.t(), Rwm = Fa[i].R * av[i].second.trk.R.t();
        rotErr.push_back(angleOf((G.R * Rws) * Rwm.t()) * 180 / M_PI);
    }
    double medRot = medianOf(rotErr);
    if (medRot > 8) { logf("якоря: повороты не совпали (медиана %.1f°) — расчёт снимков не принят", medRot); return false; }
    // Масштаб поправки у якоря. Слежение копит ошибку масштаба по пути: каждый его шаг растянут на свой текущий
    // масштаб. Поэтому масштаб видно по отношению длин отрезков между якорями: |по снимкам| / |по слежению| — это
    // масштаб в середине отрезка. Отрезки до 2.5 с, вес по длине (короткий — шумный), по времени — прямая.
    struct SegS { double t, r, w; };
    std::vector<SegS> seg;
    for (int i = 0; i < n; i++)
        for (int k = i + 1; k < n; k++) {
            double dt = (av[k].first - av[i].first) * 1e-9;
            if (dt > 2.5) break;
            double lg = norm(G.apply(av[k].second.Csfm) - G.apply(av[i].second.Csfm));
            double lt = norm(av[k].second.trk.center() - av[i].second.trk.center());
            if (lg < 0.02 || lt < 1e-6) continue; // меньше 2 см — шум снимков сравним с отрезком
            seg.push_back({(av[i].first + av[k].first) * 0.5e-9, lg / lt, lg * lg});
        }
    auto scaleAt = [&](double t, double fallback) -> double {
        double sw = 0, st = 0, sr = 0, stt = 0, str = 0;
        for (const SegS& q : seg) {
            double u = (q.t - t) / 1.5, w = q.w * std::exp(-0.5 * u * u);
            sw += w; st += w * q.t; sr += w * q.r; stt += w * q.t * q.t; str += w * q.t * q.r;
        }
        if (sw <= 0) return fallback;
        double mt = st / sw, mr = sr / sw, vt = stt / sw - mt * mt, cv = str / sw - mt * mr;
        if (vt < 0.05) return mr;
        double tc = std::max(seg.front().t - 1.5, std::min(seg.back().t + 1.5, t));
        return mr + cv / vt * (tc - mt);
    };
    const V3 c = volC_;
    std::vector<AnchorDelta> dl;
    for (int i = 0; i < n; i++) {
        const Anchor& a = av[i].second;
        // поправка «по якорю»: камера якоря точно на своё место по снимкам, поворот — по снимкам
        Sim3 L;
        M3 Rwt = a.trk.R.t(), Rws = a.Rsfm.t();
        L.R = orthonormalize((G.R * Rws) * Rwt.t());
        L.s = scaleAt(a.t * 1e-9, Fa[i].s);
        if (!(L.s > 0.5 * Fa[i].s && L.s < 2 * Fa[i].s)) L.s = Fa[i].s;
        V3 Ct = a.trk.center();
        L.t = G.apply(a.Csfm) - L.R * Ct * L.s;
        // расхождение с тем, как построено: Δ = L ∘ F⁻¹, разложить около центра объёма
        Sim3 D = compose(L, inverse(Fa[i]));
        AnchorDelta d;
        d.t = a.t;
        d.lr = logSO3(D.R);
        d.ls = std::log(D.s);
        d.tau = D.apply(c) - c;
        d.w = 1;
        dl.push_back(d);
    }
    // Сглаживание с защитой от выбросов: якорь, чьё расхождение сильно отличается от соседей, теряет вес
    deltas_ = dl;
    for (int pass = 0; pass < 2; pass++) {
        std::vector<double> res;
        for (const AnchorDelta& d : dl) res.push_back(norm(deltaAt(d.t).apply(c) - c - d.tau));
        double med = medianOf(res);
        for (size_t i = 0; i < dl.size(); i++) {
            double r = res[i] / std::max(1e-4, 3 * med);
            dl[i].w = r > 1 ? 1 / (r * r) : 1;
        }
        deltas_ = dl;
    }
    double maxTau = 0, maxS = 0;
    for (const AnchorDelta& d : dl) {
        Sim3 D = deltaAt(d.t);
        maxTau = std::max(maxTau, norm(D.apply(c) - c));
        maxS = std::max(maxS, std::fabs(D.s - 1));
    }
    anchorMode_ = true;
    {
        std::lock_guard<std::mutex> l(sm_);
        st_.anchors = n;
        st_.anchorFixMm = maxTau * 1000;
    }
    logf("якоря: %d снимков, масштаб снимков→модели ×%.4f, расхождение поворотов %.2f°, поправка модели: сдвиг центра до %.1f мм, масштаб до %.2f%%",
         n, G.s, medRot, maxTau * 1000, maxS * 100);
    return true;
}

Sim3 Engine::deltaAt(int64_t t) const {
    Sim3 D;
    if (deltas_.empty()) return D;
    const double sig = 2.0; // с: медленная часть — из якорей
    double sw = 0, ls = 0;
    V3 lr, tau;
    for (const AnchorDelta& d : deltas_) {
        double u = (d.t - t) * 1e-9 / sig, w = d.w * std::exp(-0.5 * u * u);
        sw += w; lr += d.lr * w; ls += d.ls * w; tau += d.tau * w;
    }
    if (sw < 1e-12) { // далеко от всех якорей — ближайший
        const AnchorDelta* b = &deltas_.front();
        for (const AnchorDelta& d : deltas_) if (std::llabs(d.t - t) < std::llabs(b->t - t)) b = &d;
        sw = 1; lr = b->lr; ls = b->ls; tau = b->tau;
    }
    D.R = expSO3(lr / sw);
    D.s = std::exp(ls / sw);
    const V3 c = volC_;
    D.t = c + tau / sw - D.R * c * D.s;
    return D;
}

void Engine::refuse() {
    if (!volInit_ || fused_.empty() || deltas_.empty()) return;
    const double t0 = nowMs();
    vol_.init(volC_, volSide_, cfg_.volN);
    for (FusedKF& fk : fused_) {
        fk.F = compose(deltaAt(fk.t), fk.F);
        const Sim3& L = fk.F;
        ImgF depth, w;
        depth.alloc(fk.w, fk.h);
        w.alloc(fk.w, fk.h);
        for (size_t q = 0; q < fk.d.size(); q++) {
            depth.d[q] = fk.d[q] * 1e-4f * (float)L.s;
            w.d[q] = fk.wt[q] * 0.01f;
        }
        Cam Kc = fk.K; // цвет — того же размера, что глубина
        vol_.integrate(depth, w, fk.K, L.mapPose(fk.P), *fk.rgb, Kc, cfg_.threads);
    }
    // дальше прикладывать новые карты от поправленного места
    corr_ = compose(deltaAt(fused_.back().t), corr_);
    deltas_.clear(); // расхождение приложено
    {
        std::lock_guard<std::mutex> l(sm_);
        corrShown_ = corr_;
    }
    logf("модель вплавлена заново по якорям: карт %d, %.0f мс", (int)fused_.size(), nowMs() - t0);
}

} // namespace lf
