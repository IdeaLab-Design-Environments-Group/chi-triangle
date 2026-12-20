#include <gtest/gtest.h>

#include <map>
#include <queue>
#include <utility>
#include <vector>

#include "chitri/funnel.hpp"

namespace {

using chitri::triangulation;
using chitri::vec2;

constexpr double tol = 1e-9;

void fill_neighbours(triangulation& t)
{
    std::map<std::pair<int, int>, int> owner;
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i)
        for (int e = 0; e < 3; ++e) owner[{t.triangles[i][e], t.triangles[i][(e + 1) % 3]}] = i;
    t.neighbours.assign(t.triangles.size(), {-1, -1, -1});
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i)
        for (int e = 0; e < 3; ++e) {
            const auto it = owner.find({t.triangles[i][(e + 1) % 3], t.triangles[i][e]});
            if (it != owner.end()) t.neighbours[i][e] = it->second;
        }
}

// Unit squares at the given cells split along the rising diagonal; cell i gives lower-right 2i, upper-left 2i+1.
triangulation grid(const std::vector<std::pair<int, int>>& cells)
{
    triangulation t;
    std::map<std::pair<int, int>, int> index;
    const auto vertex = [&](int x, int y) {
        const auto [it, added] = index.try_emplace({x, y}, static_cast<int>(t.vertices.size()));
        if (added) t.vertices.emplace_back(x, y);
        return it->second;
    };
    for (const auto& [x, y] : cells) {
        const int p00 = vertex(x, y);
        const int p10 = vertex(x + 1, y);
        const int p11 = vertex(x + 1, y + 1);
        const int p01 = vertex(x, y + 1);
        t.triangles.push_back({p00, p10, p11});
        t.triangles.push_back({p00, p11, p01});
    }
    fill_neighbours(t);
    return t;
}

std::vector<int> dual_path(const triangulation& t, int from, int to)
{
    std::vector<int> parent(t.triangles.size(), -2);
    std::queue<int> open;
    parent[from] = -1;
    open.push(from);
    while (!open.empty()) {
        const int cur = open.front();
        open.pop();
        for (const int nb : t.neighbours[cur])
            if (nb >= 0 && parent[nb] == -2) {
                parent[nb] = cur;
                open.push(nb);
            }
    }
    std::vector<int> path;
    for (int cur = to; cur != -1; cur = parent[cur]) path.insert(path.begin(), cur);
    return path;
}

void expect_path(const std::vector<vec2>& got, const std::vector<vec2>& want)
{
    ASSERT_EQ(got.size(), want.size());
    for (std::size_t i = 0; i < want.size(); ++i) {
        EXPECT_NEAR(got[i].x(), want[i].x(), tol) << "point " << i;
        EXPECT_NEAR(got[i].y(), want[i].y(), tol) << "point " << i;
    }
}

const std::vector<std::pair<int, int>> strip_cells{{0, 0}, {1, 0}, {2, 0}, {3, 0}};
const std::vector<std::pair<int, int>> l_cells{{0, 0}, {1, 0}, {2, 0}, {2, 1}, {2, 2}};

}  // namespace

TEST(Funnel, StraightStripGivesTwoPoints)
{
    const triangulation t = grid(strip_cells);
    const vec2 a{0.2, 0.5};
    const vec2 b{3.8, 0.5};
    expect_path(chitri::funnel(t, dual_path(t, 1, 6), a, b), {a, b});
}

TEST(Funnel, LShapeBendsAtInnerCorner)
{
    const triangulation t = grid(l_cells);
    const vec2 a{0.5, 0.5};
    const vec2 b{2.5, 2.5};
    expect_path(chitri::funnel(t, dual_path(t, 0, 9), a, b), {a, {2, 1}, b});
}

TEST(Funnel, LShapeReversedBendsAtSameCorner)
{
    const triangulation t = grid(l_cells);
    const vec2 a{2.5, 2.5};
    const vec2 b{0.5, 0.5};
    expect_path(chitri::funnel(t, dual_path(t, 9, 0), a, b), {a, {2, 1}, b});
}

TEST(Funnel, StartOnPortalEdge)
{
    const triangulation t = grid(l_cells);
    // x = 1 is the edge between triangle 0 and triangle 3
    const vec2 a{1, 0.5};
    const vec2 b{2.5, 2.5};
    expect_path(chitri::funnel(t, dual_path(t, 0, 9), a, b), {a, {2, 1}, b});
}

TEST(Funnel, EndOnPortalEdgeInStrip)
{
    const triangulation t = grid(strip_cells);
    const vec2 a{0.2, 0.5};
    // x = 3 is the edge between triangle 4 and triangle 7
    const vec2 b{3, 0.25};
    expect_path(chitri::funnel(t, dual_path(t, 1, 7), a, b), {a, b});
}

TEST(Funnel, SingleTriangleGivesEndpoints)
{
    const triangulation t = grid(strip_cells);
    const vec2 a{0.6, 0.1};
    const vec2 b{0.9, 0.5};
    expect_path(chitri::funnel(t, {0}, a, b), {a, b});
}

TEST(Funnel, EqualEndpointsGiveOnePoint)
{
    const triangulation t = grid(l_cells);
    const vec2 a{0.5, 0.25};
    expect_path(chitri::funnel(t, {0}, a, a), {a});
}
