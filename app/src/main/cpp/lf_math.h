// Малая геометрия для живой модели: векторы, повороты, решатели маленьких систем.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace lf {

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() {}
    V3(double a, double b, double c) : x(a), y(b), z(c) {}
    V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator*(double s) const { return {x * s, y * s, z * s}; }
    V3 operator/(double s) const { return {x / s, y / s, z / s}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline double dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(const V3& a) { return std::sqrt(dot(a, a)); }
inline V3 normalized(const V3& a) { double n = norm(a); return n > 1e-300 ? a / n : a; }

struct M3 {
    double m[9];
    M3() { for (double& v : m) v = 0; }
    static M3 I() { M3 r; r.m[0] = r.m[4] = r.m[8] = 1; return r; }
    static M3 rows(double a, double b, double c, double d, double e, double f, double g, double h, double i) {
        M3 r; double v[9] = {a, b, c, d, e, f, g, h, i}; std::memcpy(r.m, v, sizeof v); return r;
    }
    double& operator()(int r, int c) { return m[r * 3 + c]; }
    double operator()(int r, int c) const { return m[r * 3 + c]; }
    V3 operator*(const V3& v) const {
        return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z};
    }
    M3 operator*(const M3& b) const {
        M3 r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) {
                double s = 0;
                for (int k = 0; k < 3; k++) s += m[i * 3 + k] * b.m[k * 3 + j];
                r.m[i * 3 + j] = s;
            }
        return r;
    }
    M3 operator+(const M3& b) const { M3 r; for (int i = 0; i < 9; i++) r.m[i] = m[i] + b.m[i]; return r; }
    M3 operator*(double s) const { M3 r; for (int i = 0; i < 9; i++) r.m[i] = m[i] * s; return r; }
    M3 t() const { M3 r; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i * 3 + j] = m[j * 3 + i]; return r; }
    V3 row(int i) const { return {m[i * 3], m[i * 3 + 1], m[i * 3 + 2]}; }
};

inline M3 skew(const V3& v) { return M3::rows(0, -v.z, v.y, v.z, 0, -v.x, -v.y, v.x, 0); }

// Поворот по вектору оси*угол (формула Родрига).
inline M3 expSO3(const V3& w) {
    double th = norm(w);
    M3 K = skew(w);
    if (th < 1e-10) return M3::I() + K;
    double a = std::sin(th) / th, b = (1 - std::cos(th)) / (th * th);
    return M3::I() + K * a + (K * K) * b;
}

inline V3 logSO3(const M3& R) {
    double c = (R.m[0] + R.m[4] + R.m[8] - 1) * 0.5;
    c = std::max(-1.0, std::min(1.0, c));
    double th = std::acos(c);
    V3 v(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
    if (th < 1e-7) return v * 0.5;
    if (M_PI - th < 1e-4) { // около 180°: ось — по наибольшему диагональному элементу
        int i = R.m[0] > R.m[4] ? (R.m[0] > R.m[8] ? 0 : 2) : (R.m[4] > R.m[8] ? 1 : 2);
        V3 a;
        double d = std::sqrt(std::max(0.0, (R(i, i) + 1) * 0.5));
        double ax[3] = {0, 0, 0};
        ax[i] = d;
        for (int k = 0; k < 3; k++) if (k != i) ax[k] = R(i, k) / (2 * d);
        a = V3(ax[0], ax[1], ax[2]);
        return normalized(a) * th;
    }
    return v * (th / (2 * std::sin(th)));
}

inline double angleOf(const M3& R) { return norm(logSO3(R)); }

// Убрать накопленную неточность: снова сделать строки ортонормированными.
inline M3 orthonormalize(const M3& R) {
    V3 a = normalized(R.row(0));
    V3 b = R.row(1) - a * dot(a, R.row(1));
    b = normalized(b);
    V3 c = cross(a, b);
    return M3::rows(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
}

// Собственные числа и векторы симметричной матрицы n×n (метод Якоби).
// A портится. w — собственные числа по возрастанию, V — векторы по столбцам (V[r*n+c]).
inline void jacobiEigen(int n, double* A, double* w, double* V) {
    for (int i = 0; i < n * n; i++) V[i] = 0;
    for (int i = 0; i < n; i++) V[i * n + i] = 1;
    for (int sweep = 0; sweep < 60; sweep++) {
        double off = 0;
        for (int p = 0; p < n; p++) for (int q = p + 1; q < n; q++) off += A[p * n + q] * A[p * n + q];
        if (off < 1e-30) break;
        for (int p = 0; p < n; p++)
            for (int q = p + 1; q < n; q++) {
                double apq = A[p * n + q];
                if (std::fabs(apq) < 1e-300) continue;
                double app = A[p * n + p], aqq = A[q * n + q];
                double th = 0.5 * (aqq - app) / apq;
                double t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1));
                double c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < n; k++) {
                    double akp = A[k * n + p], akq = A[k * n + q];
                    A[k * n + p] = c * akp - s * akq;
                    A[k * n + q] = s * akp + c * akq;
                }
                for (int k = 0; k < n; k++) {
                    double apk = A[p * n + k], aqk = A[q * n + k];
                    A[p * n + k] = c * apk - s * aqk;
                    A[q * n + k] = s * apk + c * aqk;
                }
                for (int k = 0; k < n; k++) {
                    double vkp = V[k * n + p], vkq = V[k * n + q];
                    V[k * n + p] = c * vkp - s * vkq;
                    V[k * n + q] = s * vkp + c * vkq;
                }
            }
    }
    // сортировка по возрастанию
    std::vector<int> idx(n);
    for (int i = 0; i < n; i++) idx[i] = i;
    std::sort(idx.begin(), idx.end(), [&](int a, int b) { return A[a * n + a] < A[b * n + b]; });
    std::vector<double> Vs(n * n);
    for (int j = 0; j < n; j++) {
        w[j] = A[idx[j] * n + idx[j]];
        for (int r = 0; r < n; r++) Vs[r * n + j] = V[r * n + idx[j]];
    }
    for (int i = 0; i < n * n; i++) V[i] = Vs[i];
}

// Решение симметричной положительно определённой системы n×n (Холецкий). false — если вырождена.
inline bool solveSPD(int n, const double* A_, const double* b, double* x) {
    double L[36];
    if (n > 6) return false;
    for (int i = 0; i < n; i++)
        for (int j = 0; j <= i; j++) {
            double s = A_[i * n + j];
            for (int k = 0; k < j; k++) s -= L[i * n + k] * L[j * n + k];
            if (i == j) {
                if (s <= 1e-18) return false;
                L[i * n + i] = std::sqrt(s);
            } else {
                L[i * n + j] = s / L[j * n + j];
            }
        }
    double y[6];
    for (int i = 0; i < n; i++) {
        double s = b[i];
        for (int k = 0; k < i; k++) s -= L[i * n + k] * y[k];
        y[i] = s / L[i * n + i];
    }
    for (int i = n - 1; i >= 0; i--) {
        double s = y[i];
        for (int k = i + 1; k < n; k++) s -= L[k * n + i] * x[k];
        x[i] = s / L[i * n + i];
    }
    return true;
}

// Камера-точечка: проекция и обратный луч.
struct Cam {
    double fx = 1, fy = 1, cx = 0, cy = 0;
    int w = 0, h = 0;
    V3 ray(double u, double v) const { return {(u - cx) / fx, (v - cy) / fy, 1.0}; }
    bool proj(const V3& Xc, double& u, double& v) const {
        if (Xc.z <= 1e-6) return false;
        u = fx * Xc.x / Xc.z + cx;
        v = fy * Xc.y / Xc.z + cy;
        return true;
    }
    Cam scaled(double s) const { // для уменьшенной вдвое картинки s = 0.5 (центры пикселей сохраняются)
        Cam c = *this;
        c.fx = fx * s; c.fy = fy * s;
        c.cx = (cx + 0.5) * s - 0.5; c.cy = (cy + 0.5) * s - 0.5;
        c.w = (int)std::lround(w * s); c.h = (int)std::lround(h * s);
        return c;
    }
};

// Положение камеры: X_камеры = R * X_мира + t.
struct Pose {
    M3 R = M3::I();
    V3 t;
    V3 center() const { return -(R.t() * t); }
    V3 toCam(const V3& X) const { return R * X + t; }
};

// Подобие: X_модели = s·R·X_слежения + t. Поправка дрейфа слежения (сдвиг, поворот и масштаб).
struct Sim3 {
    M3 R = M3::I();
    V3 t;
    double s = 1;
    V3 apply(const V3& p) const { return R * p * s + t; }
    V3 inv(const V3& X) const { return R.t() * (X - t) / s; }
    // положение камеры в системе модели (координаты камеры умножены на s — проекция та же, глубины ×s)
    Pose mapPose(const Pose& P) const {
        Pose o;
        o.R = P.R * R.t();
        o.t = P.t * s - o.R * t;
        return o;
    }
};
// a∘b: сначала b, потом a
inline Sim3 compose(const Sim3& a, const Sim3& b) {
    Sim3 o;
    o.R = a.R * b.R;
    o.s = a.s * b.s;
    o.t = a.R * b.t * a.s + a.t;
    return o;
}
inline Sim3 inverse(const Sim3& a) {
    Sim3 o;
    o.R = a.R.t();
    o.s = 1 / a.s;
    o.t = o.R * a.t * (-o.s);
    return o;
}
// Сдвинуть подобие from на долю a к to. Разница раскладывается около точки p (поворот и масштаб — около неё,
// плюс сдвиг самой точки), и каждая часть берётся долей a.
// aS — доля масштаба (по умолчанию как у поворота и сдвига; 0 — общий масштаб не перенимать)
inline Sim3 blendToward(const Sim3& from, const Sim3& to, double a, const V3& p, double aS = -1) {
    Sim3 D = compose(to, inverse(from));
    V3 tau = D.apply(p) - p;
    Sim3 Da;
    Da.R = expSO3(logSO3(D.R) * a);
    Da.s = std::pow(D.s, aS < 0 ? a : aS);
    Da.t = p + tau * a - Da.R * p * Da.s;
    return compose(Da, from);
}


// Простой генератор случайных чисел (одинаковый на телефоне и в проверке).
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed = 88172645463325252ull) : s(seed) {}
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t)(s >> 11); }
    int below(int n) { return n <= 0 ? 0 : (int)(next() % (uint32_t)n); }
    double uni() { return (next() & 0xFFFFFF) / double(0x1000000); }
};

template <class T> T medianOf(std::vector<T> v) {
    if (v.empty()) return T(0);
    size_t k = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[k];
}

} // namespace lf
