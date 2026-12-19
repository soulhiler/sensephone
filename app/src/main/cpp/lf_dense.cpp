#include "lf_dense.h"

#include <chrono>
#include <cstdio>

namespace lf {

static double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool computeDepth(const DepthView& ref, const std::vector<const DepthView*>& src, float dmin, float dmax,
                  const DenseParams& prm, ImgF& depth, ImgF& conf, DenseStats& st) {
    const double t0 = nowMs();
    const int w = ref.gray->w, h = ref.gray->h, N = w * h, nd = prm.nd, r = prm.r;
    depth.alloc(w, h);
    conf.alloc(w, h);
    st = DenseStats();
    if (src.empty() || dmin <= 0 || dmax <= dmin * 1.05f) return false;
    const float area = (float)((2 * r + 1) * (2 * r + 1));

    // окрестности опорного кадра: среднее и разброс яркости
    std::vector<float> tmp, S1(N), S2(N), I2(N);
    for (int i = 0; i < N; i++) I2[i] = ref.gray->d[i] * ref.gray->d[i];
    boxSum(ref.gray->d.data(), S1.data(), w, h, r, tmp);
    boxSum(I2.data(), S2.data(), w, h, r, tmp);
    std::vector<float> mr(N), vr(N);
    std::vector<uint8_t> okRef(N, 0);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            int i = y * w + x;
            mr[i] = S1[i] / area;
            vr[i] = std::max(0.f, S2[i] / area - mr[i] * mr[i]);
            okRef[i] = (x >= r && y >= r && x < w - r && y < h - r && vr[i] > prm.minStd * prm.minStd) ? 1 : 0;
        }

    const float id0 = 1.f / dmax, id1 = 1.f / dmin, step = (id1 - id0) / (nd - 1);
    std::vector<uint8_t> C((size_t)N * nd, 100);
    const M3 KrInv = M3::rows(1.0 / ref.K.fx, 0, -ref.K.cx / ref.K.fx, 0, 1.0 / ref.K.fy, -ref.K.cy / ref.K.fy, 0, 0, 1);

    parallelFor(nd, prm.threads, [&](int k0, int k1) {
        std::vector<float> W(N), W2(N), RW(N), SW(N), SW2(N), SRW(N), csum(N), tmpl;
        std::vector<uint8_t> ccnt(N), bad(N);
        const float* Ir = ref.gray->d.data();
        for (int k = k0; k < k1; k++) {
            const float idk = id0 + step * k;
            std::fill(csum.begin(), csum.end(), 0.f);
            std::fill(ccnt.begin(), ccnt.end(), 0);
            for (const DepthView* s : src) {
                // X_s = (R_sr + t_sr nᵀ · 1/z) X_r для плоскости z = const в опорной камере
                M3 Rsr = s->P.R * ref.P.R.t();
                V3 tsr = s->P.t - Rsr * ref.P.t;
                M3 A = Rsr;
                A(0, 2) += tsr.x * idk;
                A(1, 2) += tsr.y * idk;
                A(2, 2) += tsr.z * idk;
                const M3 Ks = M3::rows(s->K.fx, 0, s->K.cx, 0, s->K.fy, s->K.cy, 0, 0, 1);
                const M3 Hd = Ks * A * KrInv;
                float H[9];
                for (int q = 0; q < 9; q++) H[q] = (float)Hd.m[q];
                const ImgF& Is = *s->gray;
                const int sw = Is.w;
                // отступ от края источника: окно сравнения должно целиком лежать в кадре
                const float lo = (float)(r + 1), hix = (float)(Is.w - 2 - r), hiy = (float)(Is.h - 2 - r);
                for (int y = 0; y < h; y++) {
                    float hx = H[1] * y + H[2], hy = H[4] * y + H[5], hz = H[7] * y + H[8];
                    const float* ir = Ir + (size_t)y * w;
                    float* wv = &W[(size_t)y * w];
                    float* w2 = &W2[(size_t)y * w];
                    float* rw = &RW[(size_t)y * w];
                    uint8_t* bd = &bad[(size_t)y * w];
                    for (int x = 0; x < w; x++) {
                        float pz = hz + H[6] * x;
                        float v = 0;
                        uint8_t b = 1;
                        if (pz > 1e-6f) {
                            float iz = 1.f / pz;
                            float qx = (hx + H[0] * x) * iz, qy = (hy + H[3] * x) * iz;
                            if (qx >= 0 && qy >= 0 && qx < sw - 1 && qy < Is.h - 1) {
                                int x0 = (int)qx, y0 = (int)qy;
                                float ax = qx - x0, ay = qy - y0;
                                const float* p = &Is.d[(size_t)y0 * sw + x0];
                                float a = p[0] + ax * (p[1] - p[0]);
                                float c = p[sw] + ax * (p[sw + 1] - p[sw]);
                                v = a + ay * (c - a);
                                b = (qx < lo || qy < lo || qx > hix || qy > hiy) ? 1 : 0;
                            }
                        }
                        wv[x] = v;
                        w2[x] = v * v;
                        rw[x] = v * ir[x];
                        bd[x] = b;
                    }
                }
                boxSum3(W.data(), W2.data(), RW.data(), SW.data(), SW2.data(), SRW.data(), w, h, r, tmpl);
                for (int i = 0; i < N; i++) {
                    if (!okRef[i] || bad[i]) continue;
                    float mw = SW[i] / area;
                    float vw = SW2[i] / area - mw * mw;
                    if (vw < prm.minStd * prm.minStd * 0.25f) continue;
                    float cov = SRW[i] / area - mr[i] * mw;
                    float zn = cov / std::sqrt(vr[i] * vw);
                    csum[i] += 1.f - zn;
                    ccnt[i]++;
                }
            }
            for (int i = 0; i < N; i++) {
                if (!ccnt[i]) continue;
                float c = csum[i] / ccnt[i];
                C[(size_t)i * nd + k] = (uint8_t)std::min(200.f, std::max(0.f, c * 100.f + 0.5f));
            }
        }
    });

    const double tCost = nowMs();
    // полуглобальное сглаживание по четырём направлениям
    std::vector<uint16_t> S((size_t)N * nd, 0);
    const int P1 = prm.P1, P2 = prm.P2;
    auto path = [&](int start, int stride, int len) {
        std::vector<uint16_t> Lp(nd), Lc(nd);
        uint16_t minP = 0;
        for (int s = 0; s < len; s++) {
            size_t p = (size_t)(start + s * stride);
            const uint8_t* c = &C[p * nd];
            uint16_t* acc = &S[p * nd];
            uint16_t mn = 65535;
            if (s == 0) {
                for (int d = 0; d < nd; d++) { Lc[d] = c[d]; mn = std::min(mn, Lc[d]); }
            } else {
                for (int d = 0; d < nd; d++) {
                    int best = Lp[d];
                    if (d > 0) best = std::min(best, Lp[d - 1] + P1);
                    if (d < nd - 1) best = std::min(best, Lp[d + 1] + P1);
                    best = std::min(best, minP + P2);
                    int v = c[d] + best - minP;
                    Lc[d] = (uint16_t)v;
                    mn = std::min<uint16_t>(mn, Lc[d]);
                }
            }
            for (int d = 0; d < nd; d++) acc[d] = (uint16_t)std::min(65535, acc[d] + Lc[d]);
            std::swap(Lp, Lc);
            minP = mn;
        }
    };
    parallelFor(h, prm.threads, [&](int a, int b) {
        for (int y = a; y < b; y++) { path(y * w, 1, w); path(y * w + w - 1, -1, w); }
    });
    parallelFor(w, prm.threads, [&](int a, int b) {
        for (int x = a; x < b; x++) { path(x, w, h); path((h - 1) * w + x, -w, h); }
    });

    const double tSgm = nowMs();
    st.msCost = tCost - t0;
    st.msSgm = tSgm - tCost;
    // лучшая глубина в каждой точке и проверка уверенности
    ImgF raw;
    raw.alloc(w, h);
    for (int i = 0; i < N; i++) {
        if (!okRef[i]) continue;
        const uint16_t* s = &S[(size_t)i * nd];
        int b = 0;
        for (int d = 1; d < nd; d++) if (s[d] < s[b]) b = d;
        if (b == 0 || b == nd - 1) continue;
        if (C[(size_t)i * nd + b] > prm.maxCost * 100) continue;
        int sec = 65535;
        for (int d = 0; d < nd; d++) if (std::abs(d - b) > 1) sec = std::min(sec, (int)s[d]);
        if (s[b] >= prm.uniq * sec) continue;
        float c0 = s[b - 1], c1 = s[b], c2 = s[b + 1];
        float den = c0 - 2 * c1 + c2;
        float off = den > 0 ? 0.5f * (c0 - c2) / den : 0.f;
        float idv = id0 + step * (b + std::max(-0.5f, std::min(0.5f, off)));
        if (idv > 0) {
            raw.d[i] = 1.f / idv;
            float cb = C[(size_t)i * nd + b] / 100.f;
            conf.d[i] = std::max(0.15f, std::min(1.f, 1.f - cb / prm.maxCost)) * std::min(1.f, (1.f - s[b] / (float)sec) / 0.15f + 0.3f);
        }
    }
    // проверка по каждой опоре отдельно: окно должно совпасть с обеими (блики и перекрытия совпадают только с одной)
    {
        struct SrcH { M3 M0; V3 m1; const ImgF* img; };
        std::vector<SrcH> sh;
        for (const DepthView* s : src) {
            M3 Rsr = s->P.R * ref.P.R.t();
            V3 tsr = s->P.t - Rsr * ref.P.t;
            const M3 Ks = M3::rows(s->K.fx, 0, s->K.cx, 0, s->K.fy, s->K.cy, 0, 0, 1);
            sh.push_back({Ks * Rsr * KrInv, Ks * tsr, s->gray.get()});
        }
        const ImgF& Ir = *ref.gray;
        int rejected = 0;
        for (int y = r; y < h - r; y++)
            for (int x = r; x < w - r; x++) {
                float& z = raw.d[(size_t)y * w + x];
                if (z <= 0) continue;
                const float idz = 1.f / z;
                int seen = 0, good = 0;
                float best = -1;
                for (const SrcH& q : sh) {
                    float H[9];
                    for (int k = 0; k < 9; k++) H[k] = (float)q.M0.m[k];
                    H[2] += (float)(q.m1.x * idz);
                    H[5] += (float)(q.m1.y * idz);
                    H[8] += (float)(q.m1.z * idz);
                    double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
                    bool in = true;
                    for (int dy = -r; dy <= r && in; dy++)
                        for (int dx = -r; dx <= r; dx++) {
                            float X = (float)(x + dx), Y = (float)(y + dy);
                            float pz = H[6] * X + H[7] * Y + H[8];
                            if (pz <= 1e-6f) { in = false; break; }
                            float qx = (H[0] * X + H[1] * Y + H[2]) / pz, qy = (H[3] * X + H[4] * Y + H[5]) / pz;
                            if (!insideB(*q.img, qx, qy)) { in = false; break; }
                            double a = Ir.at(x + dx, y + dy), b = bilinear(*q.img, qx, qy);
                            sa += a; sb += b; saa += a * a; sbb += b * b; sab += a * b;
                        }
                    if (!in) continue;
                    seen++;
                    double va = saa / area - (sa / area) * (sa / area), vb = sbb / area - (sb / area) * (sb / area);
                    double zn = (va > 1e-6 && vb > 1e-6) ? (sab / area - (sa / area) * (sb / area)) / std::sqrt(va * vb) : 0;
                    best = std::max(best, (float)zn);
                    if (zn > 0.55) good++;
                }
                bool keep = (seen >= 2 && good == seen) || (seen == 1 && good == 1 && best > 0.75f);
                if (!keep) { z = 0; rejected++; }
            }
        st.rejected = rejected;
    }
    // чистка: медиана 3×3 и удаление одиночных точек
    int valid = 0;
    for (int y = 1; y < h - 1; y++)
        for (int x = 1; x < w - 1; x++) {
            float c = raw.at(x, y);
            if (c <= 0) continue;
            float nb[9];
            int n = 0;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    float v = raw.at(x + dx, y + dy);
                    if (v > 0) nb[n++] = v;
                }
            if (n < 7) continue;
            std::nth_element(nb, nb + n / 2, nb + n);
            float med = nb[n / 2];
            if (std::fabs(c - med) > 0.02f * med) continue;
            depth.d[(size_t)y * w + x] = med;
            valid++;
        }
    for (int i = 0; i < N; i++) if (depth.d[i] <= 0) conf.d[i] = 0;
    st.valid = valid;
    st.ms = nowMs() - t0;
    return valid > 0;
}

// ---------------------------------------------------------------- объём

void Volume::init(const V3& center, double side, int n) {
    N = n;
    vox = (float)(side / n);
    org = center - V3(side, side, side) * 0.5;
    trunc = 4 * vox;
    tsdf_.assign((size_t)N * N * N, 1.f);
    w_.assign((size_t)N * N * N, 0.f);
    col_.assign((size_t)N * N * N * 3, 0.f);
    cw_.assign((size_t)N * N * N, 0.f);
    ready = true;
}

bool Volume::sample(const V3& p, float& f, V3& grad, float minW) const {
    if (!ready) return false;
    double gx = (p.x - org.x) / vox - 0.5, gy = (p.y - org.y) / vox - 0.5, gz = (p.z - org.z) / vox - 0.5;
    int x0 = (int)std::floor(gx), y0 = (int)std::floor(gy), z0 = (int)std::floor(gz);
    if (x0 < 0 || y0 < 0 || z0 < 0 || x0 >= N - 1 || y0 >= N - 1 || z0 >= N - 1) return false;
    float fx = (float)(gx - x0), fy = (float)(gy - y0), fz = (float)(gz - z0);
    float c[8];
    for (int k = 0; k < 8; k++) {
        size_t i = at(x0 + (k & 1), y0 + ((k >> 1) & 1), z0 + ((k >> 2) & 1));
        if (w_[i] < minW) return false;
        c[k] = tsdf_[i];
    }
    // c[k]: бит 0 — x, бит 1 — y, бит 2 — z
    auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
    float x00 = lerp(c[0], c[1], fx), x10 = lerp(c[2], c[3], fx), x01 = lerp(c[4], c[5], fx), x11 = lerp(c[6], c[7], fx);
    float y0v = lerp(x00, x10, fy), y1v = lerp(x01, x11, fy);
    f = lerp(y0v, y1v, fz);
    float dx = (1 - fy) * (1 - fz) * (c[1] - c[0]) + fy * (1 - fz) * (c[3] - c[2]) + (1 - fy) * fz * (c[5] - c[4]) + fy * fz * (c[7] - c[6]);
    float dy = (1 - fx) * (1 - fz) * (c[2] - c[0]) + fx * (1 - fz) * (c[3] - c[1]) + (1 - fx) * fz * (c[6] - c[4]) + fx * fz * (c[7] - c[5]);
    float dz = y1v - y0v;
    grad = V3(dx / vox, dy / vox, dz / vox);
    return true;
}

size_t Volume::observed() const {
    size_t c = 0;
    for (float v : w_) c += v > 0;
    return c;
}

void Volume::integrate(const ImgF& depth, const ImgF& weight, const Cam& Kd, const Pose& P, const std::vector<uint8_t>& rgb,
                       const Cam& Kc, int threads) {
    if (!ready) return;
    const int dw = depth.w, dh = depth.h, cw = Kc.w, ch = Kc.h;
    const V3 ax = V3(P.R(0, 0), P.R(1, 0), P.R(2, 0)) * vox; // шаг по x объёма в координатах камеры
    parallelFor(N, threads, [&](int z0, int z1) {
        for (int z = z0; z < z1; z++)
            for (int y = 0; y < N; y++) {
                V3 base = org + V3(0.5 * vox, (y + 0.5) * vox, (z + 0.5) * vox);
                V3 Xc = P.toCam(base);
                for (int x = 0; x < N; x++, Xc += ax) {
                    if (Xc.z < 0.02) continue;
                    const double iz = 1.0 / Xc.z;
                    int iu = (int)std::lround(Kd.fx * Xc.x * iz + Kd.cx), iv = (int)std::lround(Kd.fy * Xc.y * iz + Kd.cy);
                    if (iu < 0 || iv < 0 || iu >= dw || iv >= dh) continue;
                    const size_t pi = (size_t)iv * dw + iu;
                    float d = depth.d[pi], wp = weight.d[pi];
                    if (d <= 0 || wp <= 0) continue;
                    float sdf = d - (float)Xc.z;
                    if (sdf < -trunc) continue;
                    // перед поверхностью (пустота) — меньший вес: один сомнительный взгляд не стирает построенное
                    float wg = sdf > trunc ? 0.3f * wp : wp;
                    float tn = std::min(1.f, sdf / trunc);
                    size_t i = at(x, y, z);
                    float W = w_[i];
                    tsdf_[i] = (tsdf_[i] * W + tn * wg) / (W + wg);
                    w_[i] = std::min(W + wg, 1e5f);
                    if (std::fabs(sdf) < trunc) {
                        // цвет — с полного кадра; прямые близкие резкие взгляды весят больше (вес в квадрате)
                        double cu = Kc.fx * Xc.x * iz + Kc.cx, cv = Kc.fy * Xc.y * iz + Kc.cy;
                        int x0 = (int)cu, y0 = (int)cv;
                        if (cu < 0 || cv < 0 || x0 >= cw - 1 || y0 >= ch - 1) continue;
                        float fx = (float)(cu - x0), fy = (float)(cv - y0);
                        const uint8_t* p00 = &rgb[((size_t)y0 * cw + x0) * 3];
                        const uint8_t* p01 = p00 + 3;
                        const uint8_t* p10 = p00 + (size_t)cw * 3;
                        const uint8_t* p11 = p10 + 3;
                        float wc = wp * wp * (1.f - std::fabs(sdf) / trunc);
                        float* cc = &col_[i * 3];
                        for (int k = 0; k < 3; k++) {
                            float a = p00[k] + fx * (p01[k] - p00[k]), b = p10[k] + fx * (p11[k] - p10[k]);
                            cc[k] += wc * (a + fy * (b - a));
                        }
                        cw_[i] += wc;
                    }
                }
            }
    });
}

void Volume::extract(Mesh& out, float minW) const {
    out.v.clear();
    out.f.clear();
    if (!ready) return;
    const int M = N - 1;
    vid_.assign((size_t)M * M * M, -1);
    static const int E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int z = 0; z < M; z++)
        for (int y = 0; y < M; y++)
            for (int x = 0; x < M; x++) {
                float f[8];
                size_t ix[8];
                bool ok = true;
                int mask = 0;
                for (int c = 0; c < 8; c++) {
                    ix[c] = at(x + (c & 1), y + ((c >> 1) & 1), z + ((c >> 2) & 1));
                    if (w_[ix[c]] < minW) { ok = false; break; }
                    f[c] = tsdf_[ix[c]];
                    if (f[c] < 0) mask |= 1 << c;
                }
                if (!ok || mask == 0 || mask == 255) continue;
                double px = 0, py = 0, pz = 0;
                int ne = 0;
                for (auto& e : E) {
                    int a = e[0], b = e[1];
                    if ((f[a] < 0) == (f[b] < 0)) continue;
                    double t = f[a] / (f[a] - f[b]);
                    double ax_ = a & 1, ay = (a >> 1) & 1, az = (a >> 2) & 1;
                    double bx = b & 1, by = (b >> 1) & 1, bz = (b >> 2) & 1;
                    px += ax_ + (bx - ax_) * t;
                    py += ay + (by - ay) * t;
                    pz += az + (bz - az) * t;
                    ne++;
                }
                px /= ne; py /= ne; pz /= ne;
                double gx = (f[1] + f[3] + f[5] + f[7]) - (f[0] + f[2] + f[4] + f[6]);
                double gy = (f[2] + f[3] + f[6] + f[7]) - (f[0] + f[1] + f[4] + f[5]);
                double gz = (f[4] + f[5] + f[6] + f[7]) - (f[0] + f[1] + f[2] + f[3]);
                V3 nrm = normalized(V3(gx, gy, gz));
                float cr = 0, cg = 0, cb = 0, cw = 0, wsum = 0;
                for (int c = 0; c < 8; c++) {
                    float cwc = cw_[ix[c]];
                    if (cwc > 0) {
                        float wgt = std::fabs(f[c]) < 1.f ? 1.f - std::fabs(f[c]) + 0.05f : 0.05f;
                        cr += col_[ix[c] * 3] / cwc * wgt;
                        cg += col_[ix[c] * 3 + 1] / cwc * wgt;
                        cb += col_[ix[c] * 3 + 2] / cwc * wgt;
                        cw += wgt;
                    }
                    wsum += w_[ix[c]];
                }
                if (cw <= 0) { cr = cg = cb = 128; cw = 1; }
                vid_[((size_t)z * M + y) * M + x] = (int32_t)(out.v.size() / Mesh::VS);
                V3 P = org + V3((x + px + 0.5) * vox, (y + py + 0.5) * vox, (z + pz + 0.5) * vox);
                float vv[Mesh::VS] = {(float)P.x, (float)P.y, (float)P.z, (float)nrm.x, (float)nrm.y, (float)nrm.z,
                                      cr / cw / 255.f, cg / cw / 255.f, cb / cw / 255.f, wsum / 8};
                out.v.insert(out.v.end(), vv, vv + Mesh::VS);
            }
    auto cell = [&](int x, int y, int z) -> int32_t {
        if (x < 0 || y < 0 || z < 0 || x >= M || y >= M || z >= M) return -1;
        return vid_[((size_t)z * M + y) * M + x];
    };
    auto emit = [&](int32_t a, int32_t b, int32_t c, int32_t d, const V3& outward) {
        if (a < 0 || b < 0 || c < 0 || d < 0) return;
        auto P = [&](int32_t i) { return V3(out.v[i * Mesh::VS], out.v[i * Mesh::VS + 1], out.v[i * Mesh::VS + 2]); };
        V3 n = cross(P(b) - P(a), P(c) - P(a));
        if (dot(n, outward) < 0) { std::swap(b, d); }
        // короткая диагональ — ровнее
        if (norm(P(a) - P(c)) <= norm(P(b) - P(d))) {
            uint32_t t[6] = {(uint32_t)a, (uint32_t)b, (uint32_t)c, (uint32_t)a, (uint32_t)c, (uint32_t)d};
            out.f.insert(out.f.end(), t, t + 6);
        } else {
            uint32_t t[6] = {(uint32_t)a, (uint32_t)b, (uint32_t)d, (uint32_t)b, (uint32_t)c, (uint32_t)d};
            out.f.insert(out.f.end(), t, t + 6);
        }
    };
    for (int z = 0; z < N; z++)
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++) {
                size_t i0 = at(x, y, z);
                if (w_[i0] < minW) continue;
                float f0 = tsdf_[i0];
                if (x + 1 < N) {
                    size_t i1 = at(x + 1, y, z);
                    if (w_[i1] >= minW && (f0 < 0) != (tsdf_[i1] < 0))
                        emit(cell(x, y - 1, z - 1), cell(x, y, z - 1), cell(x, y, z), cell(x, y - 1, z), V3(tsdf_[i1] - f0, 0, 0));
                }
                if (y + 1 < N) {
                    size_t i1 = at(x, y + 1, z);
                    if (w_[i1] >= minW && (f0 < 0) != (tsdf_[i1] < 0))
                        emit(cell(x - 1, y, z - 1), cell(x, y, z - 1), cell(x, y, z), cell(x - 1, y, z), V3(0, tsdf_[i1] - f0, 0));
                }
                if (z + 1 < N) {
                    size_t i1 = at(x, y, z + 1);
                    if (w_[i1] >= minW && (f0 < 0) != (tsdf_[i1] < 0))
                        emit(cell(x - 1, y - 1, z), cell(x, y - 1, z), cell(x, y, z), cell(x - 1, y, z), V3(0, 0, tsdf_[i1] - f0));
                }
            }
}

void supportFilter(const ImgF& depth, const Cam& K, const Pose& P, const std::vector<SupportMap>& nb, float tol,
                   int minAgree, ImgF& out, SupportStats& st, int threads) {
    out.alloc(depth.w, depth.h);
    const M3 Rt = P.R.t();
    std::vector<int> pts(depth.h, 0), kept(depth.h, 0), tested(depth.h, 0);
    parallelFor(depth.h, threads, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++) {
            const float* dr = depth.row(y);
            float* orow = out.row(y);
            for (int x = 0; x < depth.w; x++) {
                const float z = dr[x];
                if (!(z > 0)) continue;
                pts[y]++;
                const V3 Xw = Rt * (K.ray(x, y) * (double)z - P.t);
                int nTest = 0, nAgree = 0;
                for (const SupportMap& m : nb) {
                    if (!m.depth || m.depth->empty()) continue;
                    const V3 Y = m.P.toCam(Xw);
                    double u, v;
                    if (!m.K.proj(Y, u, v)) continue;
                    const int ui = (int)std::floor(u + 0.5), vi = (int)std::floor(v + 0.5);
                    if (ui < 0 || vi < 0 || ui >= m.depth->w || vi >= m.depth->h) continue;
                    const float dj = m.depth->at(ui, vi);
                    if (!(dj > 0)) continue;
                    const double delta = Y.z - dj, thr = tol * dj;
                    if (delta > thr) continue;        // позади поверхности соседа — заслонена, не в счёт
                    nTest++;
                    if (std::fabs(delta) <= thr) nAgree++;
                }
                if (nTest) tested[y]++;
                if (nAgree >= std::min(nTest, minAgree)) {
                    orow[x] = z;
                    kept[y]++;
                }
            }
        }
    });
    st = SupportStats();
    for (int y = 0; y < depth.h; y++) {
        st.points += pts[y];
        st.kept += kept[y];
        st.tested += tested[y];
    }
}

void removeSmallPieces(Mesh& m, int minVerts, double fracOfLargest) {
    const int nv = m.nv(), nf = m.nf();
    if (nv == 0) return;
    std::vector<int> par(nv);
    for (int i = 0; i < nv; i++) par[i] = i;
    auto find = [&](int a) {
        while (par[a] != a) { par[a] = par[par[a]]; a = par[a]; }
        return a;
    };
    for (int t = 0; t < nf; t++) {
        int a = find((int)m.f[t * 3]), b = find((int)m.f[t * 3 + 1]), c = find((int)m.f[t * 3 + 2]);
        par[b] = a;
        par[find(c)] = a;
    }
    std::vector<int> cnt(nv, 0);
    for (int i = 0; i < nv; i++) cnt[find(i)]++;
    int largest = 0;
    for (int c : cnt) largest = std::max(largest, c);
    const int thr = std::max(minVerts, (int)(fracOfLargest * largest));
    std::vector<int> remap(nv, -1);
    std::vector<float> v2;
    v2.reserve(m.v.size());
    for (int i = 0; i < nv; i++) {
        if (cnt[find(i)] < thr) continue;
        remap[i] = (int)(v2.size() / Mesh::VS);
        v2.insert(v2.end(), m.v.begin() + (size_t)i * Mesh::VS, m.v.begin() + (size_t)i * Mesh::VS + Mesh::VS);
    }
    std::vector<uint32_t> f2;
    f2.reserve(m.f.size());
    for (int t = 0; t < nf; t++) {
        int a = remap[m.f[t * 3]], b = remap[m.f[t * 3 + 1]], c = remap[m.f[t * 3 + 2]];
        if (a < 0 || b < 0 || c < 0) continue;
        f2.push_back((uint32_t)a); f2.push_back((uint32_t)b); f2.push_back((uint32_t)c);
    }
    m.v.swap(v2);
    m.f.swap(f2);
}

bool writePlyMesh(const Mesh& m, const std::string& path, const std::string& comment) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    std::fprintf(fp, "ply\nformat binary_little_endian 1.0\ncomment Scan3D live model (metres, scale from focus)\n");
    if (!comment.empty()) std::fprintf(fp, "comment %s\n", comment.c_str());
    std::fprintf(fp,
                 "element vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                 "property float nx\nproperty float ny\nproperty float nz\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nproperty float quality\n"
                 "element face %d\nproperty list uchar int vertex_indices\nend_header\n",
                 m.nv(), m.nf());
    for (int i = 0; i < m.nv(); i++) {
        const float* v = &m.v[(size_t)i * Mesh::VS];
        std::fwrite(v, 4, 6, fp);
        uint8_t c[3] = {(uint8_t)std::min(255.f, v[6] * 255.f + 0.5f), (uint8_t)std::min(255.f, v[7] * 255.f + 0.5f),
                        (uint8_t)std::min(255.f, v[8] * 255.f + 0.5f)};
        std::fwrite(c, 1, 3, fp);
        std::fwrite(v + 9, 4, 1, fp);
    }
    for (int i = 0; i < m.nf(); i++) {
        uint8_t n = 3;
        int32_t t[3] = {(int32_t)m.f[i * 3], (int32_t)m.f[i * 3 + 1], (int32_t)m.f[i * 3 + 2]};
        std::fwrite(&n, 1, 1, fp);
        std::fwrite(t, 4, 3, fp);
    }
    std::fclose(fp);
    return true;
}

bool writePlyPoints(const std::vector<float>& p, const std::string& path) {
    FILE* fp = std::fopen(path.c_str(), "w");
    if (!fp) return false;
    int n = (int)(p.size() / 6);
    std::fprintf(fp, "ply\nformat ascii 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                     "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n", n);
    for (int i = 0; i < n; i++) {
        const float* v = &p[(size_t)i * 6];
        std::fprintf(fp, "%.5f %.5f %.5f %d %d %d\n", v[0], v[1], v[2], (int)(v[3] * 255), (int)(v[4] * 255), (int)(v[5] * 255));
    }
    std::fclose(fp);
    return true;
}

} // namespace lf
