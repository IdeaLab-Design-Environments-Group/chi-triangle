#include "chitri/homotopy.hpp"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <set>
#include <utility>

namespace chitri {

namespace {

constexpr double inside_eps = 1e-9;
constexpr int start_entry = 3;

double cross(const vec2& u, const vec2& v) { return u.x() * v.y() - u.y() * v.x(); }

bool in_triangle(const triangulation& t, int i, const vec2& p)
{
    const auto& v = t.triangles[i];
    const vec2& p0 = t.vertices[v[0]];
    const vec2& p1 = t.vertices[v[1]];
    const vec2& p2 = t.vertices[v[2]];
    const double d = cross(p1 - p0, p2 - p0);
    if (d == 0) return false;
    const double l1 = cross(p - p0, p2 - p0) / d;
    const double l2 = cross(p1 - p0, p - p0) / d;
    return l1 >= -inside_eps && l2 >= -inside_eps && 1 - l1 - l2 >= -inside_eps;
}

int containing_triangle(const triangulation& t, const vec2& p)
{
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i)
        if (in_triangle(t, i, p)) return i;
    return -1;
}

int edge_to(const triangulation& t, int from, int to)
{
    for (int e = 0; e < 3; ++e)
        if (t.neighbours[from][e] == to) return e;
    return -1;
}

vec2 edge_midpoint(const triangulation& t, int tri, int e)
{
    const auto& v = t.triangles[tri];
    return (t.vertices[v[e]] + t.vertices[v[(e + 1) % 3]]) / 2;
}

struct corridor_search {
    const triangulation& t;
    vec2 a;
    vec2 b;
    int goal;

    // A state is a triangle with the edge it was entered by; the start triangle uses start_entry and point a.
    vec2 waypoint(int tri, int entry) const { return entry == start_entry ? a : edge_midpoint(t, tri, entry); }

    double cost(const std::vector<int>& c) const
    {
        double total = 0;
        vec2 prev = a;
        for (std::size_t i = 0; i + 1 < c.size(); ++i) {
            const vec2 mid = edge_midpoint(t, c[i], edge_to(t, c[i], c[i + 1]));
            total += (mid - prev).norm();
            prev = mid;
        }
        return total + (b - prev).norm();
    }

    // Shortest walk from (tri, entry) to goal avoiding banned triangles and banned first steps.
    std::optional<std::vector<int>> shortest(int tri, int entry, const std::vector<bool>& banned,
                                             const std::set<int>& banned_next) const
    {
        const int n = static_cast<int>(t.triangles.size());
        const int sink = 4 * n;
        std::vector<double> dist(sink + 1, std::numeric_limits<double>::infinity());
        std::vector<int> parent(sink + 1, -1);
        using item = std::pair<double, int>;
        std::priority_queue<item, std::vector<item>, std::greater<>> open;
        const int origin = 4 * tri + entry;
        dist[origin] = 0;
        open.push({0, origin});
        while (!open.empty()) {
            const auto [d, s] = open.top();
            open.pop();
            if (d > dist[s]) continue;
            if (s == sink) break;
            const int cur = s / 4;
            const vec2 from = waypoint(cur, s % 4);
            const auto relax = [&](int next, double w) {
                if (d + w < dist[next]) {
                    dist[next] = d + w;
                    parent[next] = s;
                    open.push({dist[next], next});
                }
            };
            if (cur == goal) {
                relax(sink, (b - from).norm());
                continue;
            }
            for (int e = 0; e < 3; ++e) {
                const int nb = t.neighbours[cur][e];
                if (nb < 0 || e == s % 4 || banned[nb] || (s == origin && banned_next.count(nb) > 0)) continue;
                relax(4 * nb + edge_to(t, nb, cur), (edge_midpoint(t, cur, e) - from).norm());
            }
        }
        if (parent[sink] < 0) return std::nullopt;
        std::vector<int> path;
        for (int s = parent[sink]; s >= 0; s = parent[s]) path.push_back(s / 4);
        std::reverse(path.begin(), path.end());
        return path;
    }
};

bool is_simple(const std::vector<int>& c) { return std::set<int>(c.begin(), c.end()).size() == c.size(); }

}  // namespace

// Yen's k shortest simple paths; Dijkstra runs on (triangle, entry edge) states so each step costs the
// distance from the entry waypoint to the exit portal midpoint, summing to the waypoint polyline length.
std::vector<std::vector<int>> corridors(const triangulation& t, const vec2& a, const vec2& b, int k)
{
    const int from = containing_triangle(t, a);
    const int to = containing_triangle(t, b);
    if (k <= 0 || from < 0 || to < 0) return {};
    if (from == to) return {{from}};

    const corridor_search search{t, a, b, to};
    const std::vector<bool> none(t.triangles.size(), false);
    const auto first = search.shortest(from, start_entry, none, {});
    if (!first) return {};

    std::vector<std::vector<int>> found{*first};
    std::set<std::pair<double, std::vector<int>>> candidates;
    while (static_cast<int>(found.size()) < k) {
        const std::vector<int>& last = found.back();
        for (std::size_t i = 0; i + 1 < last.size(); ++i) {
            const std::vector<int> root(last.begin(), last.begin() + static_cast<std::ptrdiff_t>(i) + 1);
            std::set<int> banned_next;
            for (const auto& p : found)
                if (p.size() > i + 1 && std::equal(root.begin(), root.end(), p.begin())) banned_next.insert(p[i + 1]);
            std::vector<bool> banned(t.triangles.size(), false);
            for (std::size_t j = 0; j < i; ++j) banned[root[j]] = true;

            const int entry = i == 0 ? start_entry : edge_to(t, root[i], root[i - 1]);
            const auto spur = search.shortest(root[i], entry, banned, banned_next);
            if (!spur) continue;
            std::vector<int> path = root;
            path.insert(path.end(), spur->begin() + 1, spur->end());
            // a shortest walk can revisit a triangle through another edge; such walks are not corridors
            if (!is_simple(path) || std::find(found.begin(), found.end(), path) != found.end()) continue;
            candidates.insert({search.cost(path), std::move(path)});
        }
        if (candidates.empty()) break;
        found.push_back(candidates.begin()->second);
        candidates.erase(candidates.begin());
    }
    return found;
}

}  // namespace chitri
