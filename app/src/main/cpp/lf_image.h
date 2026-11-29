// Картинки, пирамиды, слежение за точками (KLT) и поиск углов для живой модели.
#pragma once
#include <functional>
#include <thread>
#include <vector>

#include "lf_math.h"

namespace lf {

struct ImgF {
    int w = 0, h = 0;
    std::vector<float> d;
    void alloc(int W, int H) { w = W; h = H; d.assign((size_t)W * H, 0.f); }
    float* row(int y) { return &d[(size_t)y * w]; }
    const float* row(int y) const { return &d[(size_t)y * w]; }
    float at(int x, int y) const { return d[(size_t)y * w + x]; }
    bool empty() const { return w == 0; }
};

// Значение между пикселями. Точка должна лежать внутри [0, w-1) × [0, h-1).
inline float bilinear(const ImgF& im, float x, float y) {
    int x0 = (int)x, y0 = (int)y;
    float ax = x - x0, ay = y - y0;
    const float* p = &im.d[(size_t)y0 * im.w + x0];
    float a = p[0] + ax * (p[1] - p[0]);
    float b = p[im.w] + ax * (p[im.w + 1] - p[im.w]);
    return a + ay * (b - a);
}
inline bool insideB(const ImgF& im, float x, float y, float m = 0) {
    return x >= m && y >= m && x < im.w - 1 - m && y < im.h - 1 - m;
}

void downsample2(const ImgF& src, ImgF& dst);
void gradients(const ImgF& im, ImgF& gx, ImgF& gy);
// сумма по квадратному окну (2r+1)² с обрезкой на краях
void boxSum(const float* in, float* out, int w, int h, int r, std::vector<float>& tmp);
// то же для трёх картинок за один проход
void boxSum3(const float* a, const float* b, const float* c, float* oa, float* ob, float* oc, int w, int h, int r,
             std::vector<float>& tmp);

struct Pyr {
    int n = 0;
    ImgF lv[5], gx[5], gy[5];
    void build(const ImgF& base, int levels);
};

struct P2 {
    float x = 0, y = 0;
    P2() {}
    P2(float a, float b) : x(a), y(b) {}
};

// Слежение за точками из пирамиды A в пирамиду B. pb на входе — догадка, на выходе — найденное место.
void klt(const Pyr& A, const Pyr& B, const std::vector<P2>& pa, std::vector<P2>& pb, std::vector<uint8_t>& ok,
         int half = 5, int iters = 12);

// Углы Ши–Томази на сетке ячеек; не ближе minDist к уже известным точкам.
void detectCorners(const ImgF& im, const ImgF& gx, const ImgF& gy, const std::vector<P2>& existing, int maxNew,
                   std::vector<P2>& out, int cell = 32, int border = 14, float minDist = 12);

// Параллельный цикл по [0, n): разбивка на равные куски по потокам.
void parallelFor(int n, int threads, const std::function<void(int, int)>& body);

} // namespace lf
