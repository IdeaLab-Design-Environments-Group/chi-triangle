#include "chitri/space.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace chitri {

namespace {

constexpr int direction_buckets = 6;  // 30 deg each, a cable's direction taken without its sense
constexpr double parallel_angle = M_PI / 6;
constexpr int kind_face = 0;
constexpr int kind_inside = 1;
// Cell size: points under one cell apart always share a cell, over two never do. Under the
// 0.8-width touch distance, and two cells stay under the 3.07 mm hole pitch at 22 AWG.
constexpr double cell_fraction = 0.92;

// Cell index and the neighbour on the nearer side, so points under a cell apart always share one.
std::array<int, 2> cells(double x)
{
    const double f = std::floor(x);
    const int i = static_cast<int>(f);
    return {i, x - f < 0.5 ? i - 1 : i + 1};
}

std::array<int, 2> buckets(const vec2& d)
{
    double a = std::atan2(d.y(), d.x());
    if (a < 0) a += M_PI;
    if (a >= M_PI) a -= M_PI;
    const double x = a / (M_PI / direction_buckets);
    const int i = static_cast<int>(std::floor(x)) % direction_buckets;
    const int near = x - std::floor(x) < 0.5 ? i - 1 : i + 1;
    return {i, (near + direction_buckets) % direction_buckets};
}

// Visits parameters t along a segment of length len at most `step` apart, the first and last
// margins left out, with the length each sample stands for.
template <typename F>
void along(double len, double margin_a, double margin_b, double step, F visit)
{
    if (len <= margin_a + margin_b) return;
    const double inner = len - margin_a - margin_b;
    const int n = std::max(1, static_cast<int>(std::ceil(inner / step)));
    for (int k = 0; k <= n; ++k) visit((margin_a + inner * k / n) / len, inner / (n + 1));
}

template <typename F>
void along(double len, double margin, double step, F visit)
{
    along(len, margin, margin, step, visit);
}

void unique(std::vector<space_key>& keys)
{
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
}

double point_segment(const vec3& p, const vec3& a, const vec3& b)
{
    const vec3 d = b - a;
    const double t = std::clamp((p - a).dot(d) / std::max(d.squaredNorm(), 1e-12), 0.0, 1.0);
    return (p - (a + t * d)).norm();
}

}  // namespace

std::vector<space_key> face_space(int face, layer_side side, const vec2& a, const vec2& b, double cable,
                                  double free_a, double free_b)
{
    std::vector<space_key> out;
    const vec2 d = b - a;
    const auto dir = buckets(d);
    const int plane = 2 * face + (side == layer_side::bottom ? 1 : 0);
    const double c = cell_fraction * cable;
    const auto claim = [&](double t, double) {
        const vec2 p = (a + t * d) / c;
        for (const int i : cells(p.x()))
            for (const int j : cells(p.y()))
                for (const int k : dir) out.push_back({kind_face, plane, i, j, 0, k});
    };
    along(d.norm(), free_a < 0 ? cable : free_a, free_b < 0 ? cable : free_b, c / 2, claim);
    // a run shorter than its two ends still lies at its middle
    if (out.empty() && free_a < 0 && free_b < 0 && d.norm() > 0) claim(0.5, 0);
    unique(out);
    return out;
}

std::vector<space_key> inside_space(const vec3& a, const vec3& b, double cable)
{
    std::vector<space_key> out;
    const vec3 d = b - a;
    const double c = cell_fraction * cable;
    along(d.norm(), cable, c / 2, [&](double t, double) {
        const vec3 p = (a + t * d) / c;
        for (const int i : cells(p.x()))
            for (const int j : cells(p.y()))
                for (const int k : cells(p.z())) out.push_back({kind_inside, 0, i, j, k, 0});
    });
    unique(out);
    return out;
}

double parallel_overlap(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable)
{
    const vec2 da = a1 - a0;
    const vec2 db = b1 - b0;
    if (da.norm() <= 0 || db.norm() <= 0) return 0;
    const double cosine = std::abs(da.normalized().dot(db.normalized()));
    if (cosine < std::cos(parallel_angle)) return 0;
    const vec3 p0{b0.x(), b0.y(), 0};
    const vec3 p1{b1.x(), b1.y(), 0};
    double close = 0;
    along(da.norm(), cable, cable / 8, [&](double t, double ds) {
        const vec2 q = a0 + t * da;
        if (point_segment({q.x(), q.y(), 0}, p0, p1) < touch_fraction * cable) close += ds;
    });
    return close;
}

double inside_gap(const vec3& a0, const vec3& a1, const vec3& b0, const vec3& b1, double cable)
{
    double gap = std::numeric_limits<double>::infinity();
    const vec3 da = a1 - a0;
    const vec3 db = b1 - b0;
    const double lb = db.norm();
    if (lb <= 2 * cable) return gap;
    const vec3 c0 = b0 + db * (cable / lb);
    const vec3 c1 = b1 - db * (cable / lb);
    along(da.norm(), cable, cable / 8, [&](double t, double) { gap = std::min(gap, point_segment(a0 + t * da, c0, c1)); });
    return gap;
}

}  // namespace chitri
