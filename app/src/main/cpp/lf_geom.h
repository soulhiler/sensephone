// Геометрия слежения: положение камеры по точкам, начальная пара кадров, триангуляция.
#pragma once
#include <vector>

#include "lf_math.h"

namespace lf {

struct Obs {
    V3 X;          // точка в мире
    double u, v;   // где она видна на кадре, пкс
};

double reprojErr(const Cam& K, const Pose& P, const Obs& o);

// Поворот известен (от гироскопа) — ищем только сдвиг по двум точкам за раз. Быстро и устойчиво к выбросам.
bool ransacTranslation(const Cam& K, const M3& R, const std::vector<Obs>& obs, V3& t, std::vector<uint8_t>& inl,
                       double thrPx, int iters, Rng& rng);

// Уточнение всех шести степеней свободы (Гаусс–Ньютон с ослаблением выбросов). Возвращает число согласных точек.
int refinePose(const Cam& K, Pose& P, const std::vector<Obs>& obs, std::vector<uint8_t>& inl, double huberPx,
               double thrPx, int iters);

// Начальная пара: R — поворот камеры k в системе первой камеры (от гироскопа), x — лучи (z=1).
// Находит направление сдвига центра C (единичной длины) и согласные пары.
bool initTwoView(const Cam& K, const M3& R, const std::vector<V3>& x0, const std::vector<V3>& xk, V3& C,
                 std::vector<uint8_t>& inl, double thrPx, Rng& rng);

// Пересечение двух лучей (середина общего перпендикуляра). false — если почти параллельны или точка позади.
bool triangulate(const V3& C1, const V3& d1, const V3& C2, const V3& d2, V3& X, double& parallaxDeg);

// Точка по многим лучам: накопитель A = Σ(I − ddᵀ), b = Σ(I − ddᵀ)C.
struct RayAcc {
    double A[6] = {0, 0, 0, 0, 0, 0}; // xx xy xz yy yz zz
    double b[3] = {0, 0, 0};
    int n = 0;
    void add(const V3& C, const V3& dir);
    bool solve(V3& X) const;
};

} // namespace lf

namespace lf {

// Совместное уточнение положений нескольких ключевых кадров и точек (связка, «bundle adjustment»),
// плюс мягкая привязка поворотов между соседними кадрами к гироскопу.
struct BAObs {
    int cam, pt;
    double u, v;
};
struct BARot {
    int i, j;   // кадры
    M3 Rij;     // поворот камеры j в осях камеры i (по гироскопу)
    double sigma; // рад
};
struct BAResult {
    double rms0 = 0, rms1 = 0;
    int iters = 0;
};
BAResult bundleAdjust(const Cam& K, std::vector<Pose>& poses, const std::vector<uint8_t>& fixedPose, std::vector<V3>& pts,
                      const std::vector<BAObs>& obs, const std::vector<BARot>& rots, int iters, double huberPx);

} // namespace lf

namespace lf {
// Подобие по парам точек: dst ≈ s·R·src + t (метод Хорна с кватернионом). Нужно ≥ 3 точек не на одной прямой.
bool fitSim3(const std::vector<V3>& src, const std::vector<V3>& dst, Sim3& out);
// Плавный переход между двумя подобиями (a при α=0, b при α=1)
Sim3 lerpSim3(const Sim3& a, const Sim3& b, double alpha);
} // namespace lf
