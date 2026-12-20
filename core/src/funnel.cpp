#include "chitri/funnel.hpp"

#include <cmath>
#include <cstddef>

namespace chitri {

namespace {

struct portal {
    vec2 left;
    vec2 right;
};

// > 0 when p lies left of the ray from o through q.
double cross(const vec2& o, const vec2& q, const vec2& p)
{
    const vec2 u = q - o;
    const vec2 v = p - o;
    return u.x() * v.y() - u.y() * v.x();
}

bool same_point(const vec2& p, const vec2& q) { return (p - q).squaredNorm() < 1e-18; }

bool on_portal(const vec2& p, const portal& g)
{
    const vec2 d = g.right - g.left;
    const double len2 = d.squaredNorm();
    if (len2 == 0) return same_point(p, g.left);
    const double s = (p - g.left).dot(d) / len2;
    return std::abs(cross(g.left, g.right, p)) <= 1e-9 * len2 && s >= -1e-9 && s <= 1 + 1e-9;
}

// Leaving `from` through its CCW edge (v[e], v[e+1]), v[e+1] is on the traveller's left.
portal shared_portal(const triangulation& t, int from, int to)
{
    const auto& tri = t.triangles[from];
    for (int e = 0; e < 3; ++e)
        if (t.neighbours[from][e] == to) return {t.vertices[tri[(e + 1) % 3]], t.vertices[tri[e]]};
    return {};
}

std::vector<portal> portals(const triangulation& t, const std::vector<int>& corridor, const vec2& a, const vec2& b)
{
    std::vector<portal> inner;
    for (std::size_t i = 0; i + 1 < corridor.size(); ++i) inner.push_back(shared_portal(t, corridor[i], corridor[i + 1]));
    // an endpoint on a portal would open the funnel to a straight angle, so start or stop past it
    auto first = inner.begin();
    while (first != inner.end() && on_portal(a, *first)) ++first;
    auto last = inner.end();
    while (last != first && on_portal(b, *(last - 1))) --last;

    std::vector<portal> out{{a, a}};
    out.insert(out.end(), first, last);
    out.push_back({b, b});
    return out;
}

std::vector<vec2> pull_string(const std::vector<portal>& ps)
{
    std::vector<vec2> path{ps.front().left};
    vec2 apex = ps.front().left;
    vec2 left = apex;
    vec2 right = apex;
    std::size_t left_i = 0;
    std::size_t right_i = 0;

    const auto restart_at = [&](const vec2& p, std::size_t i) {
        if (!same_point(path.back(), p)) path.push_back(p);
        apex = left = right = p;
        left_i = right_i = i;
    };

    for (std::size_t i = 1; i < ps.size(); ++i) {
        const auto& [l, r] = ps[i];
        // right side may only swing inwards; crossing the left side makes the left point a corner
        if (cross(apex, right, r) >= 0) {
            if (same_point(apex, right) || cross(apex, left, r) < 0) {
                right = r;
                right_i = i;
            } else {
                restart_at(left, left_i);
                i = left_i;
                continue;
            }
        }
        if (cross(apex, left, l) <= 0) {
            if (same_point(apex, left) || cross(apex, right, l) > 0) {
                left = l;
                left_i = i;
            } else {
                restart_at(right, right_i);
                i = right_i;
                continue;
            }
        }
    }
    if (!same_point(path.back(), ps.back().left)) path.push_back(ps.back().left);
    return path;
}

}  // namespace

std::vector<vec2> funnel(const triangulation& t, const std::vector<int>& corridor, const vec2& a, const vec2& b)
{
    if (same_point(a, b)) return {a};
    if (corridor.empty()) return {};
    if (corridor.size() == 1) return {a, b};
    return pull_string(portals(t, corridor, a, b));
}

}  // namespace chitri
