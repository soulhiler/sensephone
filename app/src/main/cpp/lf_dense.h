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

bool computeDepth(const DepthView& ref, const std::vector<const DepthView*>& src, float dmin, float dmax,
                  const DenseParams& prm, ImgF& depth, DenseStats& st);

struct Mesh {
    std::vector<float> v;     // по 9 чисел на вершину: x y z nx ny nz r g b (цвет 0..1)
    std::vector<uint32_t> f;  // по 3 номера на треугольник
    int nv() const { return (int)(v.size() / 9); }
    int nf() const { return (int)(f.size() / 3); }
};

class Volume {
public:
    int N = 0;
    float vox = 0;
    V3 org;  // угол куба (центр нулевой ячейки — org + vox/2)
    bool ready = false;
    void init(const V3& center, double side, int n);
    // depth и rgb — одного размера (rgb по 3 байта), K и P — для них
    void integrate(const ImgF& depth, const std::vector<uint8_t>& rgb, const Cam& K, const Pose& P, float trunc,
                   int threads);
    void extract(Mesh& out, int minW) const;
    size_t observed() const;

private:
    std::vector<float> tsdf_;
    std::vector<uint8_t> w_, col_;
    mutable std::vector<int32_t> vid_;
    size_t at(int x, int y, int z) const { return ((size_t)z * N + y) * N + x; }
};

bool writePlyMesh(const Mesh& m, const std::string& path);
// убрать оторванные куски: меньше minVerts вершин или меньше доли от самого большого куска
void removeSmallPieces(Mesh& m, int minVerts, double fracOfLargest);
bool writePlyPoints(const std::vector<float>& xyzrgb, const std::string& path); // по 6 чисел, цвет 0..1

} // namespace lf
