#include "lf_geom.h"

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
