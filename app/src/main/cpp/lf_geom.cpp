#include "lf_geom.h"

#include <array>
#include <cmath>

namespace lf {

double reprojErr(const Cam& K, const Pose& P, const Obs& o) {
    V3 Xc = P.toCam(o.X);
    double u, v;
    if (!K.proj(Xc, u, v)) return 1e9;
    double du = u - o.u, dv = v - o.v;
    return std::sqrt(du * du + dv * dv);
}

static bool solveT(const Cam& K, const std::vector<V3>& Y, const std::vector<Obs>& obs, const int* idx, int n, V3& t) {
    double A[9] = {0}, b[3] = {0};
    for (int k = 0; k < n; k++) {
        int i = idx[k];
        double xn = (obs[i].u - K.cx) / K.fx, yn = (obs[i].v - K.cy) / K.fy;
        const V3& y = Y[i];
        double r1[3] = {1, 0, -xn}, b1 = xn * y.z - y.x;
        double r2[3] = {0, 1, -yn}, b2 = yn * y.z - y.y;
        for (int a = 0; a < 3; a++) {
            for (int c = 0; c < 3; c++) A[a * 3 + c] += r1[a] * r1[c] + r2[a] * r2[c];
            b[a] += r1[a] * b1 + r2[a] * b2;
        }
    }
    double x[3];
    if (!solveSPD(3, A, b, x)) return false;
    t = V3(x[0], x[1], x[2]);
    return true;
}

bool ransacTranslation(const Cam& K, const M3& R, const std::vector<Obs>& obs, V3& t, std::vector<uint8_t>& inl,
                       double thrPx, int iters, Rng& rng) {
    const int n = (int)obs.size();
    inl.assign(n, 0);
    if (n < 3) return false;
    std::vector<V3> Y(n);
    for (int i = 0; i < n; i++) Y[i] = R * obs[i].X;
    Pose P;
    P.R = R;
    int bestCnt = -1;
    V3 bestT;
    std::vector<uint8_t> cur(n);
    for (int it = 0; it < iters; it++) {
        int idx[2] = {rng.below(n), rng.below(n)};
        if (idx[0] == idx[1]) continue;
        V3 tt;
        if (!solveT(K, Y, obs, idx, 2, tt)) continue;
        P.t = tt;
        int cnt = 0;
        for (int i = 0; i < n; i++) {
            cur[i] = reprojErr(K, P, obs[i]) < thrPx;
            cnt += cur[i];
        }
        if (cnt > bestCnt) {
            bestCnt = cnt;
            bestT = tt;
            inl = cur;
            if (cnt > n * 0.9) break;
        }
    }
    if (bestCnt < 3) return false;
    std::vector<int> ids;
    for (int i = 0; i < n; i++) if (inl[i]) ids.push_back(i);
    V3 tt;
    if (solveT(K, Y, obs, ids.data(), (int)ids.size(), tt)) {
        P.t = tt;
        int cnt = 0;
        std::vector<uint8_t> cur2(n);
        for (int i = 0; i < n; i++) { cur2[i] = reprojErr(K, P, obs[i]) < thrPx; cnt += cur2[i]; }
        if (cnt >= bestCnt) { bestT = tt; inl = cur2; }
    }
    t = bestT;
    return true;
}

int refinePose(const Cam& K, Pose& P, const std::vector<Obs>& obs, std::vector<uint8_t>& inl, double huberPx,
               double thrPx, int iters) {
    const int n = (int)obs.size();
    if ((int)inl.size() != n) inl.assign(n, 1);
    for (int it = 0; it < iters; it++) {
        double H[36] = {0}, g[6] = {0};
        int used = 0;
        for (int i = 0; i < n; i++) {
            if (!inl[i]) continue;
            V3 Xc = P.toCam(obs[i].X);
            if (Xc.z < 1e-4) continue;
            double iz = 1.0 / Xc.z;
            double u = K.fx * Xc.x * iz + K.cx, v = K.fy * Xc.y * iz + K.cy;
            double ru = u - obs[i].u, rv = v - obs[i].v;
            double e = std::sqrt(ru * ru + rv * rv);
            double w = e < huberPx ? 1.0 : huberPx / e;
            V3 au(K.fx * iz, 0, -K.fx * Xc.x * iz * iz), av(0, K.fy * iz, -K.fy * Xc.y * iz * iz);
            V3 pu = cross(Xc, au), pv = cross(Xc, av);
            double Ju[6] = {pu.x, pu.y, pu.z, au.x, au.y, au.z};
            double Jv[6] = {pv.x, pv.y, pv.z, av.x, av.y, av.z};
            for (int a = 0; a < 6; a++) {
                g[a] += w * (Ju[a] * ru + Jv[a] * rv);
                for (int c = 0; c < 6; c++) H[a * 6 + c] += w * (Ju[a] * Ju[c] + Jv[a] * Jv[c]);
            }
            used++;
        }
        if (used < 4) break;
        for (int a = 0; a < 6; a++) H[a * 6 + a] *= 1.0 + 1e-4;
        double mg[6], d[6];
        for (int a = 0; a < 6; a++) mg[a] = -g[a];
        if (!solveSPD(6, H, mg, d)) break;
        V3 dphi(d[0], d[1], d[2]), dt(d[3], d[4], d[5]);
        M3 dR = expSO3(dphi);
        P.R = orthonormalize(dR * P.R);
        P.t = dR * P.t + dt;
        if (norm(dphi) < 1e-7 && norm(dt) < 1e-7) break;
    }
    int cnt = 0;
    for (int i = 0; i < n; i++) {
        inl[i] = reprojErr(K, P, obs[i]) < thrPx;
        cnt += inl[i];
    }
    return cnt;
}

static double epiErr(const Cam& K, const M3& R, const V3& C, const V3& x0, const V3& xk) {
    // X_k = Rᵀ (X_0 − C): E = [t]× Rᵀ, t = −Rᵀ C
    M3 Rt = R.t();
    V3 t = -(Rt * C);
    M3 E = skew(t) * Rt;
    V3 lk = E * x0;
    V3 l0 = E.t() * xk;
    double dk = std::fabs(dot(xk, lk)) / std::sqrt(lk.x * lk.x + lk.y * lk.y + 1e-30);
    double d0 = std::fabs(dot(x0, l0)) / std::sqrt(l0.x * l0.x + l0.y * l0.y + 1e-30);
    return std::max(dk, d0) * K.fx;
}

bool initTwoView(const Cam& K, const M3& R, const std::vector<V3>& x0, const std::vector<V3>& xk, V3& C,
                 std::vector<uint8_t>& inl, double thrPx, Rng& rng) {
    const int n = (int)x0.size();
    inl.assign(n, 0);
    if (n < 12) return false;
    std::vector<V3> nn(n);
    for (int i = 0; i < n; i++) nn[i] = cross(normalized(x0[i]), normalized(R * xk[i]));
    int best = -1;
    V3 bestC;
    std::vector<uint8_t> cur(n);
    for (int it = 0; it < 200; it++) {
        int a = rng.below(n), b = rng.below(n);
        if (a == b) continue;
        V3 c = cross(nn[a], nn[b]);
        if (norm(c) < 1e-9) continue;
        c = normalized(c);
        int cnt = 0;
        for (int i = 0; i < n; i++) {
            cur[i] = epiErr(K, R, c, x0[i], xk[i]) < thrPx;
            cnt += cur[i];
        }
        if (cnt > best) { best = cnt; bestC = c; inl = cur; }
    }
    if (best < 10) return false;
    // уточнение: направление, ближе всего перпендикулярное всем нормалям согласных пар
    for (int round = 0; round < 2; round++) {
        double M[9] = {0};
        for (int i = 0; i < n; i++) {
            if (!inl[i]) continue;
            const V3& v = nn[i];
            double a[3] = {v.x, v.y, v.z};
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) M[r * 3 + c] += a[r] * a[c];
        }
        double w[3], V[9];
        jacobiEigen(3, M, w, V);
        bestC = normalized(V3(V[0], V[3], V[6]));
        int cnt = 0;
        for (int i = 0; i < n; i++) { inl[i] = epiErr(K, R, bestC, x0[i], xk[i]) < thrPx; cnt += inl[i]; }
        best = cnt;
    }
    // знак: точки должны быть перед обеими камерами
    int pos = 0, neg = 0;
    for (int i = 0; i < n; i++) {
        if (!inl[i]) continue;
        V3 X;
        double par;
        V3 d0 = normalized(x0[i]), dk = normalized(R * xk[i]);
        if (triangulate(V3(), d0, bestC, dk, X, par)) pos++;
        if (triangulate(V3(), d0, -bestC, dk, X, par)) neg++;
    }
    C = neg > pos ? -bestC : bestC;
    return best >= 10;
}

bool triangulate(const V3& C1, const V3& d1, const V3& C2, const V3& d2, V3& X, double& parallaxDeg) {
    V3 w0 = C1 - C2;
    double a = dot(d1, d1), b = dot(d1, d2), c = dot(d2, d2), d = dot(d1, w0), e = dot(d2, w0);
    double den = a * c - b * b;
    double cs = b / std::sqrt(a * c);
    parallaxDeg = std::acos(std::max(-1.0, std::min(1.0, cs))) * 180.0 / M_PI;
    if (den < 1e-12) return false;
    double s = (b * e - c * d) / den, u = (a * e - b * d) / den;
    X = (C1 + d1 * s + C2 + d2 * u) * 0.5;
    return s > 0 && u > 0;
}

void RayAcc::add(const V3& C, const V3& dir) {
    V3 d = normalized(dir);
    double M[6] = {1 - d.x * d.x, -d.x * d.y, -d.x * d.z, 1 - d.y * d.y, -d.y * d.z, 1 - d.z * d.z};
    for (int i = 0; i < 6; i++) A[i] += M[i];
    b[0] += M[0] * C.x + M[1] * C.y + M[2] * C.z;
    b[1] += M[1] * C.x + M[3] * C.y + M[4] * C.z;
    b[2] += M[2] * C.x + M[4] * C.y + M[5] * C.z;
    n++;
}

bool RayAcc::solve(V3& X) const {
    if (n < 2) return false;
    double M[9] = {A[0], A[1], A[2], A[1], A[3], A[4], A[2], A[4], A[5]};
    double x[3];
    if (!solveSPD(3, M, b, x)) return false;
    X = V3(x[0], x[1], x[2]);
    return true;
}

} // namespace lf

namespace lf {

static bool cholSolve(int n, std::vector<double>& A, std::vector<double>& b) {
    for (int j = 0; j < n; j++) {
        double s = A[j * n + j];
        for (int k = 0; k < j; k++) s -= A[j * n + k] * A[j * n + k];
        if (s <= 1e-12) return false;
        double d = std::sqrt(s);
        A[j * n + j] = d;
        for (int i = j + 1; i < n; i++) {
            double t = A[i * n + j];
            for (int k = 0; k < j; k++) t -= A[i * n + k] * A[j * n + k];
            A[i * n + j] = t / d;
        }
    }
    for (int i = 0; i < n; i++) {
        double s = b[i];
        for (int k = 0; k < i; k++) s -= A[i * n + k] * b[k];
        b[i] = s / A[i * n + i];
    }
    for (int i = n - 1; i >= 0; i--) {
        double s = b[i];
        for (int k = i + 1; k < n; k++) s -= A[k * n + i] * b[k];
        b[i] = s / A[i * n + i];
    }
    return true;
}

static bool inv3(const double* a, double* o) {
    double det = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
    if (std::fabs(det) < 1e-18) return false;
    double id = 1.0 / det;
    o[0] = (a[4] * a[8] - a[5] * a[7]) * id;
    o[1] = (a[2] * a[7] - a[1] * a[8]) * id;
    o[2] = (a[1] * a[5] - a[2] * a[4]) * id;
    o[3] = (a[5] * a[6] - a[3] * a[8]) * id;
    o[4] = (a[0] * a[8] - a[2] * a[6]) * id;
    o[5] = (a[2] * a[3] - a[0] * a[5]) * id;
    o[6] = (a[3] * a[7] - a[4] * a[6]) * id;
    o[7] = (a[1] * a[6] - a[0] * a[7]) * id;
    o[8] = (a[0] * a[4] - a[1] * a[3]) * id;
    return true;
}

static double baCost(const Cam& K, const std::vector<Pose>& P, const std::vector<V3>& X, const std::vector<BAObs>& obs,
                     const std::vector<BARot>& rots, double hub, double* rms) {
    double c = 0, se = 0;
    int n = 0;
    for (const BAObs& o : obs) {
        V3 Xc = P[o.cam].toCam(X[o.pt]);
        double e;
        if (Xc.z < 1e-4) e = 50;
        else {
            double du = K.fx * Xc.x / Xc.z + K.cx - o.u, dv = K.fy * Xc.y / Xc.z + K.cy - o.v;
            e = std::sqrt(du * du + dv * dv);
        }
        c += e < hub ? e * e : 2 * hub * e - hub * hub;
        se += std::min(e * e, 100.0);
        n++;
    }
    for (const BARot& r : rots) {
        M3 Rest = P[r.i].R * P[r.j].R.t();
        V3 e = logSO3(r.Rij.t() * Rest);
        c += dot(e, e) / (r.sigma * r.sigma);
    }
    if (rms) *rms = n ? std::sqrt(se / n) : 0;
    return c;
}

BAResult bundleAdjust(const Cam& K, std::vector<Pose>& poses, const std::vector<uint8_t>& fixedPose, std::vector<V3>& pts,
                      const std::vector<BAObs>& obs, const std::vector<BARot>& rots, int iters, double hub) {
    BAResult res;
    const int nc = (int)poses.size(), np = (int)pts.size();
    std::vector<int> pidx(nc, -1);
    int nfree = 0;
    for (int i = 0; i < nc; i++) if (!fixedPose[i]) pidx[i] = nfree++;
    const int N = 6 * nfree;
    std::vector<std::vector<int>> ofPt(np);
    for (int k = 0; k < (int)obs.size(); k++) ofPt[obs[k].pt].push_back(k);
    double lambda = 1e-3;
    double cost = baCost(K, poses, pts, obs, rots, hub, &res.rms0);
    res.rms1 = res.rms0;
    std::vector<double> Jp(obs.size() * 12), Jl(obs.size() * 6), E(obs.size() * 2), W(obs.size());
    for (int it = 0; it < iters; it++) {
        // производные и остатки
        for (int k = 0; k < (int)obs.size(); k++) {
            const BAObs& o = obs[k];
            const Pose& P = poses[o.cam];
            V3 Xc = P.toCam(pts[o.pt]);
            if (Xc.z < 1e-4) { W[k] = 0; continue; }
            double iz = 1.0 / Xc.z;
            double du = K.fx * Xc.x * iz + K.cx - o.u, dv = K.fy * Xc.y * iz + K.cy - o.v;
            double e = std::sqrt(du * du + dv * dv);
            W[k] = e < hub ? 1.0 : hub / e;
            E[k * 2] = du;
            E[k * 2 + 1] = dv;
            V3 au(K.fx * iz, 0, -K.fx * Xc.x * iz * iz), av(0, K.fy * iz, -K.fy * Xc.y * iz * iz);
            V3 pu = cross(Xc, au), pv = cross(Xc, av);
            double* jp = &Jp[k * 12];
            double ju[6] = {pu.x, pu.y, pu.z, au.x, au.y, au.z}, jv[6] = {pv.x, pv.y, pv.z, av.x, av.y, av.z};
            for (int a = 0; a < 6; a++) { jp[a] = ju[a]; jp[6 + a] = jv[a]; }
            V3 lu = P.R.t() * au, lv = P.R.t() * av; // d e / d X = (d e / d Xc) R
            double* jl = &Jl[k * 6];
            jl[0] = lu.x; jl[1] = lu.y; jl[2] = lu.z; jl[3] = lv.x; jl[4] = lv.y; jl[5] = lv.z;
        }
        std::vector<double> H((size_t)N * N, 0.0), g(N, 0.0);
        // привязка к гироскопу
        for (const BARot& r : rots) {
            M3 Rest = poses[r.i].R * poses[r.j].R.t();
            V3 e = logSO3(r.Rij.t() * Rest);
            double w = 1.0 / (r.sigma * r.sigma);
            M3 Ji = Rest.t(), Jj = M3::I() * -1.0;
            int ci = pidx[r.i], cj = pidx[r.j];
            const M3* J[2] = {&Ji, &Jj};
            int cc[2] = {ci, cj};
            for (int a = 0; a < 2; a++) {
                if (cc[a] < 0) continue;
                for (int p = 0; p < 3; p++) {
                    double gp = 0;
                    for (int q = 0; q < 3; q++) gp += (*J[a])(q, p) * e[q];
                    g[cc[a] * 6 + p] += w * gp;
                    for (int b = 0; b < 2; b++) {
                        if (cc[b] < 0) continue;
                        for (int s = 0; s < 3; s++) {
                            double h = 0;
                            for (int q = 0; q < 3; q++) h += (*J[a])(q, p) * (*J[b])(q, s);
                            H[(size_t)(cc[a] * 6 + p) * N + cc[b] * 6 + s] += w * h;
                        }
                    }
                }
            }
        }
        // кадры с кадрами напрямую
        for (int k = 0; k < (int)obs.size(); k++) {
            int c = pidx[obs[k].cam];
            if (c < 0 || W[k] == 0) continue;
            const double* jp = &Jp[k * 12];
            for (int a = 0; a < 6; a++) {
                g[c * 6 + a] += W[k] * (jp[a] * E[k * 2] + jp[6 + a] * E[k * 2 + 1]);
                for (int b = 0; b < 6; b++)
                    H[(size_t)(c * 6 + a) * N + c * 6 + b] += W[k] * (jp[a] * jp[b] + jp[6 + a] * jp[6 + b]);
            }
        }
        // точки исключаем (дополнение Шура): точка решается отдельно через кадры
        std::vector<double> Hinv(np * 9, 0.0), bl(np * 3, 0.0);
        std::vector<uint8_t> okPt(np, 0);
        for (int p = 0; p < np; p++) {
            double Hl[9] = {0};
            double b[3] = {0};
            for (int k : ofPt[p]) {
                if (W[k] == 0) continue;
                const double* jl = &Jl[k * 6];
                for (int a = 0; a < 3; a++) {
                    b[a] += W[k] * (jl[a] * E[k * 2] + jl[3 + a] * E[k * 2 + 1]);
                    for (int c = 0; c < 3; c++) Hl[a * 3 + c] += W[k] * (jl[a] * jl[c] + jl[3 + a] * jl[3 + c]);
                }
            }
            for (int a = 0; a < 3; a++) Hl[a * 4] = Hl[a * 4] * (1 + lambda) + 1e-9;
            if (!inv3(Hl, &Hinv[p * 9])) continue;
            okPt[p] = 1;
            for (int a = 0; a < 3; a++) bl[p * 3 + a] = b[a];
            // Hpl[k] = W Jpᵀ Jl (6×3); S -= Hpl Hl⁻¹ Hplᵀ; g -= Hpl Hl⁻¹ b
            std::vector<std::pair<int, std::array<double, 18>>> hp;
            for (int k : ofPt[p]) {
                int c = pidx[obs[k].cam];
                if (c < 0 || W[k] == 0) continue;
                std::array<double, 18> m{};
                const double* jp = &Jp[k * 12];
                const double* jl = &Jl[k * 6];
                for (int a = 0; a < 6; a++)
                    for (int s = 0; s < 3; s++) m[a * 3 + s] = W[k] * (jp[a] * jl[s] + jp[6 + a] * jl[3 + s]);
                hp.emplace_back(c, m);
            }
            const double* Hi = &Hinv[p * 9];
            for (auto& A : hp) {
                double AH[18]; // A Hl⁻¹
                for (int a = 0; a < 6; a++)
                    for (int s = 0; s < 3; s++) {
                        double v = 0;
                        for (int q = 0; q < 3; q++) v += A.second[a * 3 + q] * Hi[q * 3 + s];
                        AH[a * 3 + s] = v;
                    }
                for (int a = 0; a < 6; a++) {
                    double v = 0;
                    for (int q = 0; q < 3; q++) v += AH[a * 3 + q] * b[q];
                    g[A.first * 6 + a] -= v;
                }
                for (auto& B : hp)
                    for (int a = 0; a < 6; a++)
                        for (int s = 0; s < 6; s++) {
                            double v = 0;
                            for (int q = 0; q < 3; q++) v += AH[a * 3 + q] * B.second[s * 3 + q];
                            H[(size_t)(A.first * 6 + a) * N + B.first * 6 + s] -= v;
                        }
            }
        }
        for (int i = 0; i < N; i++) H[(size_t)i * N + i] = H[(size_t)i * N + i] * (1 + lambda) + 1e-9;
        std::vector<double> dp(N);
        for (int i = 0; i < N; i++) dp[i] = -g[i];
        if (N > 0 && !cholSolve(N, H, dp)) { lambda *= 10; continue; }
        // шаг для точек
        std::vector<Pose> P2 = poses;
        std::vector<V3> X2 = pts;
        for (int i = 0; i < nc; i++) {
            int c = pidx[i];
            if (c < 0) continue;
            V3 dphi(dp[c * 6], dp[c * 6 + 1], dp[c * 6 + 2]), dt(dp[c * 6 + 3], dp[c * 6 + 4], dp[c * 6 + 5]);
            M3 dR = expSO3(dphi);
            P2[i].R = orthonormalize(dR * poses[i].R);
            P2[i].t = dR * poses[i].t + dt;
        }
        for (int p = 0; p < np; p++) {
            if (!okPt[p]) continue;
            double r[3] = {bl[p * 3], bl[p * 3 + 1], bl[p * 3 + 2]};
            for (int k : ofPt[p]) {
                int c = pidx[obs[k].cam];
                if (c < 0 || W[k] == 0) continue;
                const double* jp = &Jp[k * 12];
                const double* jl = &Jl[k * 6];
                for (int s = 0; s < 3; s++) {
                    double v = 0;
                    for (int a = 0; a < 6; a++) v += W[k] * (jp[a] * jl[s] + jp[6 + a] * jl[3 + s]) * dp[c * 6 + a];
                    r[s] += v;
                }
            }
            const double* Hi = &Hinv[p * 9];
            X2[p] = pts[p] - V3(Hi[0] * r[0] + Hi[1] * r[1] + Hi[2] * r[2], Hi[3] * r[0] + Hi[4] * r[1] + Hi[5] * r[2],
                                Hi[6] * r[0] + Hi[7] * r[1] + Hi[8] * r[2]);
        }
        double rms;
        double c2 = baCost(K, P2, X2, obs, rots, hub, &rms);
        res.iters = it + 1;
        if (c2 < cost) {
            poses = P2;
            pts = X2;
            bool small = cost - c2 < 1e-6 * cost;
            cost = c2;
            res.rms1 = rms;
            lambda = std::max(1e-7, lambda / 3);
            if (small) break;
        } else {
            lambda *= 10;
        }
    }
    return res;
}

} // namespace lf

namespace lf {

bool fitSim3(const std::vector<V3>& src, const std::vector<V3>& dst, Sim3& out) {
    const size_t n = src.size();
    if (n < 3 || dst.size() != n) return false;
    V3 ms, md;
    for (size_t i = 0; i < n; i++) { ms += src[i]; md += dst[i]; }
    ms = ms / (double)n;
    md = md / (double)n;
    double S[3][3] = {{0}}, ss = 0;
    for (size_t i = 0; i < n; i++) {
        V3 a = src[i] - ms, b = dst[i] - md;
        double av[3] = {a.x, a.y, a.z}, bv[3] = {b.x, b.y, b.z};
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) S[r][c] += av[r] * bv[c];
        ss += dot(a, a);
    }
    if (ss < 1e-18) return false;
    double N[16] = {S[0][0] + S[1][1] + S[2][2], S[1][2] - S[2][1], S[2][0] - S[0][2], S[0][1] - S[1][0],
                    S[1][2] - S[2][1], S[0][0] - S[1][1] - S[2][2], S[0][1] + S[1][0], S[2][0] + S[0][2],
                    S[2][0] - S[0][2], S[0][1] + S[1][0], -S[0][0] + S[1][1] - S[2][2], S[1][2] + S[2][1],
                    S[0][1] - S[1][0], S[2][0] + S[0][2], S[1][2] + S[2][1], -S[0][0] - S[1][1] + S[2][2]};
    double w[4], V[16];
    jacobiEigen(4, N, w, V);
    double qw = V[3], qx = V[7], qy = V[11], qz = V[15]; // наибольшее собственное число — последнее
    double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= qn; qx /= qn; qy /= qn; qz /= qn;
    M3 R = M3::rows(1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
                    2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
                    2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy));
    double num = 0;
    for (size_t i = 0; i < n; i++) num += dot(dst[i] - md, R * (src[i] - ms));
    out.R = R;
    out.s = num / ss;
    if (out.s <= 0) return false;
    out.t = md - R * ms * out.s;
    return true;
}

Sim3 lerpSim3(const Sim3& a, const Sim3& b, double al) {
    Sim3 o;
    o.R = orthonormalize(a.R * expSO3(logSO3(a.R.t() * b.R) * al));
    o.s = std::exp((1 - al) * std::log(a.s) + al * std::log(b.s));
    o.t = a.t * (1 - al) + b.t * al;
    return o;
}

} // namespace lf
