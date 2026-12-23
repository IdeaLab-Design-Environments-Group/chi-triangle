#include "chitri/overlap.hpp"

#include <algorithm>
#include <cmath>

namespace chitri {

namespace {

constexpr double parallel_angle = M_PI / 6;

double point_segment(const vec2& p, const vec2& a, const vec2& b)
{
    const vec2 d = b - a;
    const double t = d.squaredNorm() > 0 ? std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
    return (p - (a + t * d)).norm();
}

double cross2(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

// Whether two segments cross at a point inside both.
bool segments_cross(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1)
{
    const vec2 da = a1 - a0;
    const vec2 db = b1 - b0;
    const double den = cross2(da, db);
    if (std::abs(den) < 1e-12) return false;
    const double t = cross2(b0 - a0, db) / den;
    const double u = cross2(b0 - a0, da) / den;
    constexpr double eps = 1e-9;
    return t > eps && t < 1 - eps && u > eps && u < 1 - eps;
}

}  // namespace

double strip_overlap(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable)
{
    const vec2 da = a1 - a0;
    const vec2 db = b1 - b0;
    const double len = da.norm();
    if (len <= 2 * cable || db.norm() <= 0) return 0;
    if (std::abs(da.normalized().dot(db.normalized())) < std::cos(parallel_angle)) return 0;
    const double inner = len - 2 * cable;
    const int samples = std::max(1, static_cast<int>(std::ceil(inner / (cable / 8))));
    const double ds = inner / samples;
    double close = 0;
    for (int i = 0; i < samples; ++i) {
        const vec2 q = a0 + da * ((cable + (i + 0.5) * ds) / len);
        if (point_segment(q, b0, b1) < strip_touch_fraction * cable) close += ds;
    }
    return close;
}

bool same_strip(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable)
{
    return strip_overlap(a0, a1, b0, b1, cable) > cable || strip_overlap(b0, b1, a0, a1, cable) > cable;
}

bool cables_clash(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable)
{
    for (const vec2& a : {a0, a1})
        for (const vec2& b : {b0, b1})
            if ((a - b).norm() < 1e-6) return same_strip(a0, a1, b0, b1, cable);
    if (segments_cross(a0, a1, b0, b1)) return true;
    const double gap = std::min({point_segment(a0, b0, b1), point_segment(a1, b0, b1), point_segment(b0, a0, a1),
                                 point_segment(b1, a0, a1)});
    return gap < cable - 1e-6;
}

}  // namespace chitri
