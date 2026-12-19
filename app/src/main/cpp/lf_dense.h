// Плотная глубина ключевого кадра по двум соседним (перебор плоскостей + полуглобальное сглаживание)
// и сшивание карт глубины в объём (TSDF) с выделением поверхности.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "lf_image.h"

namespace lf {

struct DepthView {
    std::shared_ptr<const ImgF> gray;  // уменьшенная вдвое яркость (общая, не меняется)
    Cam K;      // калибровка для неё
    Pose P;     // мир → камера
};

struct DenseParams {
    int nd = 64;           // сколько глубин перебирать
    int r = 2;             // окно сравнения (2r+1)²
    int P1 = 8, P2 = 40;   // штрафы сглаживания (в сотых долях стоимости)
    float maxCost = 0.45f; // 1 − корреляция в лучшей глубине не больше этого
    float uniq = 0.96f;    // лучшая сумма меньше второй хотя бы на 4%
    float minStd = 4.0f;   // ниже — участок без рисунка (или только шум матрицы), глубину не верим
    int threads = 4;
};

struct DenseStats {
    int valid = 0;
    double ms = 0, msCost = 0, msSgm = 0;
    int rejected = 0;   // отброшено проверкой по каждой опоре
};

// conf — уверенность каждой точки глубины (0…1): насколько хорошо совпали окна
bool computeDepth(const DepthView& ref, const std::vector<const DepthView*>& src, float dmin, float dmax,
                  const DenseParams& prm, ImgF& depth, ImgF& conf, DenseStats& st);

struct Mesh {
    static constexpr int VS = 10; // чисел на вершину: x y z nx ny nz r g b изученность (сумма весов взглядов)
    std::vector<float> v;
    std::vector<uint32_t> f;  // по 3 номера на треугольник
    int nv() const { return (int)(v.size() / VS); }
    int nf() const { return (int)(f.size() / 3); }
};

class Volume {
public:
    int N = 0;
    float vox = 0;
    V3 org;  // угол куба (центр нулевой ячейки — org + vox/2)
    bool ready = false;
    void init(const V3& center, double side, int n);
    // Вплавить карту глубины. weight — вес каждой точки (качество взгляда, 0…~2), той же величины, что depth;
    // Kd — для них. Цвет — с полного кадра rgb (по 3 байта) с калибровкой Kc; положение P общее.
    // Ничего не забывается: форма и цвет — средние по всем взглядам с их весами.
    void integrate(const ImgF& depth, const ImgF& weight, const Cam& Kd, const Pose& P, const std::vector<uint8_t>& rgb,
                   const Cam& Kc, int threads);
    void extract(Mesh& out, float minW) const;
    size_t observed() const;
    // значение (−1…1, доля от trunc) и его наклон на метр в точке мира; false — если рядом мало наблюдений
    bool sample(const V3& p, float& f, V3& grad, float minW) const;
    float trunc = 0;   // толщина слоя вокруг поверхности, м (4 ячейки)

private:
    std::vector<float> tsdf_, w_;
    std::vector<float> col_, cw_;   // сумма цвета×вес и сумма весов цвета
    mutable std::vector<int32_t> vid_;
    size_t at(int x, int y, int z) const { return ((size_t)z * N + y) * N + x; }
};

// Фильтр согласия карт (с 0.27; приём из FeedForward for LichtFeld Studio, check_support). Точка карты остаётся,
// если соседние карты, которые её видят, согласны с её глубиной. Точка позади поверхности соседа заслонена и не в
// счёт; точка перед ней (сосед видит сквозь неё дальше) — против. Нужно minAgree согласных, а если проверивших
// меньше — все проверившие (края, которые больше никто не видел, остаются). Проверено повтором вплавления миски
// и коробки: точек дальше 3 мм от уточнённой модели 28% → 22–24% и 72% → 62% (docs/hypotheses.md, Г-13).
struct SupportMap {
    const ImgF* depth = nullptr;   // глубина соседа (0 — нет), те же единицы, что у проверяемой карты
    Cam K;                         // калибровка под размер его карты
    Pose P;                        // мир → камера
};
struct SupportStats {
    int points = 0, kept = 0, tested = 0;   // точек карты, оставлено, проверено хотя бы одним соседом
};
void supportFilter(const ImgF& depth, const Cam& K, const Pose& P, const std::vector<SupportMap>& nb, float tol,
                   int minAgree, ImgF& out, SupportStats& st, int threads);

bool writePlyMesh(const Mesh& m, const std::string& path, const std::string& comment = ""); // comment — ещё строки «comment …»
// убрать оторванные куски: меньше minVerts вершин или меньше доли от самого большого куска
void removeSmallPieces(Mesh& m, int minVerts, double fracOfLargest);
bool writePlyPoints(const std::vector<float>& xyzrgb, const std::string& path); // по 6 чисел, цвет 0..1

} // namespace lf
