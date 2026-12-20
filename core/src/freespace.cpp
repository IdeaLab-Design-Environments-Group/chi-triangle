#include "chitri/freespace.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include <CDT.h>
#include <clipper2/clipper.h>

namespace chitri {

namespace {

constexpr int clip_precision = 6;
constexpr double miter_limit = 2.0;
constexpr double eps = 1e-9;

double cross(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

vec2 left_normal(const vec2& d) { return {-d.y(), d.x()}; }

double signed_area(const polygon& ring)
{
    double sum = 0;
    for (std::size_t i = 0; i < ring.size(); ++i) sum += cross(ring[i], ring[(i + 1) % ring.size()]);
    return sum / 2;
}

polygon oriented(polygon ring, bool ccw)
{
    if ((signed_area(ring) > 0) != ccw) std::reverse(ring.begin(), ring.end());
    return ring;
}

Clipper2Lib::PathD to_path(const polygon& ring)
{
    Clipper2Lib::PathD path;
    path.reserve(ring.size());
    for (const vec2& p : oriented(ring, true)) path.emplace_back(p.x(), p.y());
    return path;
}

polygon to_ring(const Clipper2Lib::PathD& path)
{
    polygon ring;
    ring.reserve(path.size());
    for (const auto& p : path) ring.emplace_back(p.x, p.y);
    return ring;
}

void collect(const Clipper2Lib::PolyPathD& node, region& r)
{
    for (const auto& child : node) {
        const polygon ring = to_ring(child->Polygon());
        if (child->IsHole())
            r.holes.push_back(oriented(ring, false));
        else
            r.outer.push_back(oriented(ring, true));
        collect(*child, r);
    }
}

std::vector<const polygon*> rings_of(const region& r)
{
    std::vector<const polygon*> rings;
    for (const polygon& p : r.outer) rings.push_back(&p);
    for (const polygon& p : r.holes) rings.push_back(&p);
    return rings;
}

bool on_segment(const vec2& p, const vec2& a, const vec2& b)
{
    const vec2 d = b - a;
    const double len = d.norm();
    if (len < eps) return (p - a).norm() <= eps;
    if (std::abs(cross(d, p - a)) / len > eps) return false;
    const double t = d.dot(p - a) / (len * len);
    return t >= -eps / len && t <= 1 + eps / len;
}

// Winding number of ring around p; CCW counts +1.
int winding(const polygon& ring, const vec2& p)
{
    int w = 0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const vec2& a = ring[i];
        const vec2& b = ring[(i + 1) % ring.size()];
        if (a.y() <= p.y()) {
            if (b.y() > p.y() && cross(b - a, p - a) > 0) ++w;
        } else if (b.y() <= p.y() && cross(b - a, p - a) < 0) {
            --w;
        }
    }
    return w;
}

// Parameters along a->b where it meets the ring edge c->d.
void add_crossings(const vec2& a, const vec2& b, const vec2& c, const vec2& d, std::vector<double>& ts)
{
    const vec2 ab = b - a;
    const double len2 = ab.squaredNorm();
    for (const vec2& q : {c, d})
        if (on_segment(q, a, b)) ts.push_back(ab.dot(q - a) / len2);
    const vec2 cd = d - c;
    const double denom = cross(ab, cd);
    if (std::abs(denom) < eps) return;
    const double t = cross(c - a, cd) / denom;
    const double u = cross(c - a, ab) / denom;
    if (t > 0 && t < 1 && u >= 0 && u <= 1) ts.push_back(t);
}

triangulation from_cdt(const CDT::Triangulation<double>& cdt)
{
    triangulation t;
    t.vertices.reserve(cdt.vertices.size());
    for (const auto& v : cdt.vertices) t.vertices.emplace_back(v.x, v.y);
    t.triangles.reserve(cdt.triangles.size());
    for (const auto& tri : cdt.triangles)
        t.triangles.push_back({static_cast<int>(tri.vertices[0]), static_cast<int>(tri.vertices[1]),
                               static_cast<int>(tri.vertices[2])});

    // CDT orders neighbours differently, so pair triangles up by shared edge instead
    std::map<std::pair<int, int>, std::pair<int, int>> open;
    t.neighbours.assign(t.triangles.size(), {-1, -1, -1});
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i)
        for (int k = 0; k < 3; ++k) {
            const int a = t.triangles[i][k];
            const int b = t.triangles[i][(k + 1) % 3];
            const auto key = std::minmax(a, b);
            if (cdt.fixedEdges.count(CDT::Edge(a, b))) continue;
            const auto it = open.find(key);
            if (it == open.end()) {
                open.emplace(key, std::pair{i, k});
                continue;
            }
            t.neighbours[i][k] = it->second.first;
            t.neighbours[it->second.first][it->second.second] = i;
            open.erase(it);
        }
    return t;
}

}  // namespace

region free_region(const polygon& tile, const std::vector<polygon>& obstacles, double margin)
{
    using namespace Clipper2Lib;
    const PathsD inset = InflatePaths({to_path(tile)}, -margin, JoinType::Miter, EndType::Polygon, miter_limit,
                                      clip_precision);
    PathsD blocked;
    for (const polygon& o : obstacles) blocked.push_back(to_path(o));
    blocked = Union(blocked, FillRule::NonZero, clip_precision);
    blocked = InflatePaths(blocked, margin, JoinType::Miter, EndType::Polygon, miter_limit, clip_precision);

    PolyTreeD tree;
    BooleanOp(ClipType::Difference, FillRule::NonZero, inset, blocked, tree, clip_precision);
    region r;
    collect(tree, r);
    return r;
}

double area(const region& r)
{
    double sum = 0;
    for (const polygon& p : r.outer) sum += std::abs(signed_area(p));
    for (const polygon& p : r.holes) sum -= std::abs(signed_area(p));
    return sum;
}

bool contains(const region& r, const vec2& p)
{
    int w = 0;
    for (const polygon* ring : rings_of(r)) {
        for (std::size_t i = 0; i < ring->size(); ++i)
            if (on_segment(p, (*ring)[i], (*ring)[(i + 1) % ring->size()])) return true;
        w += winding(*ring, p);
    }
    // winding rather than outer/hole tests, so islands inside holes work
    return w > 0;
}

bool segment_inside(const region& r, const vec2& a, const vec2& b)
{
    if (!contains(r, a) || !contains(r, b)) return false;
    if ((b - a).norm() < eps) return true;
    std::vector<double> ts{0, 1};
    for (const polygon* ring : rings_of(r))
        for (std::size_t i = 0; i < ring->size(); ++i)
            add_crossings(a, b, (*ring)[i], (*ring)[(i + 1) % ring->size()], ts);
    std::sort(ts.begin(), ts.end());
    for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
        const double t0 = std::clamp(ts[i], 0.0, 1.0);
        const double t1 = std::clamp(ts[i + 1], 0.0, 1.0);
        if (t1 - t0 < eps) continue;
        if (!contains(r, a + (b - a) * ((t0 + t1) / 2))) return false;
    }
    return true;
}

std::vector<corner> free_corners(const region& r)
{
    // free space lies left of every ring edge: outers CCW, holes CW
    std::vector<corner> corners;
    for (const polygon* ring : rings_of(r)) {
        const std::size_t n = ring->size();
        for (std::size_t i = 0; i < n; ++i) {
            const vec2& prev = (*ring)[(i + n - 1) % n];
            const vec2& here = (*ring)[i];
            const vec2& next = (*ring)[(i + 1) % n];
            const vec2 d_in = (here - prev).normalized();
            const vec2 d_out = (next - here).normalized();
            if (cross(d_in, d_out) >= -eps) continue;
            corners.push_back({here, (left_normal(d_in) + left_normal(d_out)).normalized()});
        }
    }
    return corners;
}

triangulation triangulate(const region& r)
{
    std::vector<CDT::V2d<double>> points;
    std::vector<CDT::Edge> edges;
    for (const polygon* ring : rings_of(r)) {
        const auto first = static_cast<CDT::VertInd>(points.size());
        const auto n = static_cast<CDT::VertInd>(ring->size());
        for (const vec2& p : *ring) points.emplace_back(p.x(), p.y());
        for (CDT::VertInd i = 0; i < n; ++i) edges.emplace_back(first + i, first + (i + 1) % n);
    }
    if (points.size() < 3) return {};
    CDT::RemoveDuplicatesAndRemapEdges(points, edges);
    CDT::Triangulation<double> cdt;
    cdt.insertVertices(points);
    cdt.insertEdges(edges);
    cdt.eraseOuterTrianglesAndHoles();
    return from_cdt(cdt);
}

int locate(const triangulation& t, const vec2& p)
{
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i) {
        const auto& v = t.triangles[i];
        bool inside = true;
        for (int k = 0; k < 3 && inside; ++k) {
            const vec2& a = t.vertices[v[k]];
            const vec2& b = t.vertices[v[(k + 1) % 3]];
            inside = cross(b - a, p - a) >= -eps * (b - a).norm();
        }
        if (inside) return i;
    }
    return -1;
}

}  // namespace chitri
