// Uniform grid over the image for fixed-radius and nearest-neighbour queries (decode.cpp's Index,
// with reusable buffers so a frame does not allocate).
#pragma once
#include <cmath>
#include <vector>

#include "common.hpp"

namespace live {

struct P2 {
    double x, y;
};

struct GridIndex {
    double CELL = 24.0;
    const std::vector<P2> *pts = nullptr;
    double x0 = 0, y0 = 0;
    int nx = 0, ny = 0;
    std::vector<int> head, items, cell, fill;   // CSR: points of cell c are items[head[c] .. head[c + 1])

    void build(const std::vector<P2> &p) {
        pts = &p;
        double x1 = -INF, y1 = -INF;
        x0 = y0 = INF;
        for (const P2 &q : p) {
            x0 = std::min(x0, q.x);
            y0 = std::min(y0, q.y);
            x1 = std::max(x1, q.x);
            y1 = std::max(y1, q.y);
        }
        if (p.empty()) x0 = y0 = x1 = y1 = 0;
        nx = std::min(400, int((x1 - x0) / CELL) + 1);
        ny = std::min(400, int((y1 - y0) / CELL) + 1);
        head.assign(size_t(nx) * ny + 1, 0);
        items.resize(p.size());
        cell.resize(p.size());
        for (size_t i = 0; i < p.size(); i++) {
            cell[i] = cx(p[i].x) + nx * cy(p[i].y);
            head[cell[i] + 1]++;
        }
        for (int c = 0; c < nx * ny; c++) head[c + 1] += head[c];
        fill.assign(head.begin(), head.end() - 1);
        for (size_t i = 0; i < p.size(); i++) items[fill[cell[i]]++] = int(i);
    }
    int cx(double x) const { return std::min(nx - 1, std::max(0, int((x - x0) / CELL))); }
    int cy(double y) const { return std::min(ny - 1, std::max(0, int((y - y0) / CELL))); }

    // Calls f(index) for every point in the cells within r of (x, y) (a superset).
    template <class F>
    void around(double x, double y, double r, F f) const {
        if (nx == 0) return;
        int a0 = int(std::floor((x - r - x0) / CELL)), a1 = int(std::floor((x + r - x0) / CELL));
        int b0 = int(std::floor((y - r - y0) / CELL)), b1 = int(std::floor((y + r - y0) / CELL));
        a0 = std::max(a0, 0);
        b0 = std::max(b0, 0);
        a1 = std::min(a1, nx - 1);
        b1 = std::min(b1, ny - 1);
        for (int b = b0; b <= b1; b++)
            for (int c = b * nx + a0, e = b * nx + a1; c <= e; c++)
                for (int k = head[c]; k < head[c + 1]; k++) f(items[k]);
    }

    // Two nearest points strictly closer than bound (index -1 / distance inf if none).
    void nearest2(double qx, double qy, double bound, double &d1, int &i1, double &d2, int &i2) const {
        d1 = d2 = INF;
        i1 = i2 = -1;
        if (!pts || pts->empty()) return;
        const auto &P = *pts;
        auto consider = [&](int j) {
            double d = std::hypot(P[j].x - qx, P[j].y - qy);
            if (d >= bound) return;
            if (d < d1) { d2 = d1; i2 = i1; d1 = d; i1 = j; }
            else if (d < d2) { d2 = d; i2 = j; }
        };
        if (bound < INF) {
            around(qx, qy, bound, consider);
            return;
        }
        int ca = int(std::floor((qx - x0) / CELL)), cb = int(std::floor((qy - y0) / CELL));
        for (int ring = 0;; ring++) {
            for (int b = cb - ring; b <= cb + ring; b++) {
                if (b < 0 || b >= ny) continue;
                bool edge = b == cb - ring || b == cb + ring;
                for (int a = ca - ring; a <= ca + ring; a += edge ? 1 : 2 * ring) {
                    if (a >= 0 && a < nx) {
                        int c = b * nx + a;
                        for (int k = head[c]; k < head[c + 1]; k++) consider(items[k]);
                    }
                    if (ring == 0) break;
                }
            }
            if (d2 <= ring * CELL) return;
            if (ca - ring < 0 && cb - ring < 0 && ca + ring >= nx && cb + ring >= ny) return;
        }
    }
};

}  // namespace live
