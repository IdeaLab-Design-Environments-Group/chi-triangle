#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "chitri/funnel.hpp"
#include "chitri/homotopy.hpp"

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

// 3x3 square with a 1x1 hole in the middle, eight triangles around the hole.
triangulation square_ring()
{
    triangulation t;
    t.vertices = {{0, 0}, {3, 0}, {3, 3}, {0, 3}, {1, 1}, {2, 1}, {2, 2}, {1, 2}};
    for (int k = 0; k < 4; ++k) {
        const int o0 = k;
        const int o1 = (k + 1) % 4;
        const int i0 = 4 + k;
        const int i1 = 4 + (k + 1) % 4;
        t.triangles.push_back({o0, o1, i1});
        t.triangles.push_back({o0, i1, i0});
    }
    fill_neighbours(t);
    return t;
}

// n x n unit squares, each split along its rising diagonal.
triangulation grid(int n)
{
    triangulation t;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x) t.vertices.emplace_back(x, y);
    const auto id = [n](int x, int y) { return y * (n + 1) + x; };
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            t.triangles.push_back({id(x, y), id(x + 1, y), id(x + 1, y + 1)});
            t.triangles.push_back({id(x, y), id(x + 1, y + 1), id(x, y + 1)});
        }
    fill_neighbours(t);
    return t;
}

vec2 portal_midpoint(const triangulation& t, int from, int to)
{
    for (int e = 0; e < 3; ++e)
        if (t.neighbours[from][e] == to)
            return (t.vertices[t.triangles[from][e]] + t.vertices[t.triangles[from][(e + 1) % 3]]) / 2;
    ADD_FAILURE() << "triangles " << from << " and " << to << " are not neighbours";
    return vec2::Zero();
}

double corridor_cost(const triangulation& t, const std::vector<int>& c, const vec2& a, const vec2& b)
{
    double cost = 0;
    vec2 prev = a;
    for (std::size_t i = 0; i + 1 < c.size(); ++i) {
        const vec2 mid = portal_midpoint(t, c[i], c[i + 1]);
        cost += (mid - prev).norm();
        prev = mid;
    }
    return cost + (b - prev).norm();
}

double path_length(const std::vector<vec2>& p)
{
    double len = 0;
    for (std::size_t i = 0; i + 1 < p.size(); ++i) len += (p[i + 1] - p[i]).norm();
    return len;
}

void expect_valid(const triangulation& t, const std::vector<std::vector<int>>& cs)
{
    for (const auto& c : cs) {
        EXPECT_EQ(std::set<int>(c.begin(), c.end()).size(), c.size()) << "corridor repeats a triangle";
        for (std::size_t i = 0; i + 1 < c.size(); ++i) {
            const auto& nb = t.neighbours[c[i]];
            EXPECT_NE(std::find(nb.begin(), nb.end(), c[i + 1]), nb.end()) << "step " << i << " is not a neighbour";
        }
    }
    EXPECT_EQ(std::set<std::vector<int>>(cs.begin(), cs.end()).size(), cs.size()) << "duplicate corridor";
}

void all_simple_paths(const triangulation& t, int cur, int goal, std::vector<int>& path, std::vector<bool>& used,
                      std::vector<std::vector<int>>& out)
{
    if (cur == goal) {
        out.push_back(path);
        return;
    }
    for (const int nb : t.neighbours[cur])
        if (nb >= 0 && !used[nb]) {
            used[nb] = true;
            path.push_back(nb);
            all_simple_paths(t, nb, goal, path, used, out);
            path.pop_back();
            used[nb] = false;
        }
}

const vec2 ring_left{0.5, 1.5};
const vec2 ring_right{2.5, 1.5};

}  // namespace

TEST(Corridors, RingHasTwoCorridorsShortestFirst)
{
    const triangulation t = square_ring();
    const auto cs = chitri::corridors(t, ring_left, ring_right, 5);
    ASSERT_EQ(cs.size(), 2u);
    expect_valid(t, cs);
    EXPECT_LE(corridor_cost(t, cs[0], ring_left, ring_right), corridor_cost(t, cs[1], ring_left, ring_right) + tol);
    for (const auto& c : cs) {
        EXPECT_EQ(c.front(), cs[0].front());
        EXPECT_EQ(c.back(), cs[0].back());
    }
}

TEST(Corridors, RingFunnelPathsAreMirrorImages)
{
    const triangulation t = square_ring();
    const auto cs = chitri::corridors(t, ring_left, ring_right, 5);
    ASSERT_EQ(cs.size(), 2u);
    const auto p0 = chitri::funnel(t, cs[0], ring_left, ring_right);
    const auto p1 = chitri::funnel(t, cs[1], ring_left, ring_right);
    ASSERT_EQ(p0.size(), 4u);
    ASSERT_EQ(p1.size(), 4u);
    EXPECT_NEAR(path_length(p0), path_length(p1), tol);
    EXPECT_NEAR(path_length(p0), 1 + std::sqrt(2.0), tol);
    for (std::size_t i = 0; i < p0.size(); ++i) {
        EXPECT_NEAR(p0[i].x(), p1[i].x(), tol);
        EXPECT_NEAR(p0[i].y(), 3 - p1[i].y(), tol);
    }
}

TEST(Corridors, KOneGivesOnlyShortest)
{
    const triangulation t = square_ring();
    const auto all = chitri::corridors(t, ring_left, ring_right, 5);
    const auto one = chitri::corridors(t, ring_left, ring_right, 1);
    ASSERT_EQ(one.size(), 1u);
    ASSERT_FALSE(all.empty());
    EXPECT_EQ(one[0], all[0]);
}

TEST(Corridors, NonPositiveKGivesNone)
{
    EXPECT_TRUE(chitri::corridors(square_ring(), ring_left, ring_right, 0).empty());
}

TEST(Corridors, SameTriangleGivesOneCorridor)
{
    const triangulation t = square_ring();
    const auto cs = chitri::corridors(t, {0.5, 0.2}, {1.5, 0.3}, 5);
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_EQ(cs[0], std::vector<int>{0});
}

TEST(Corridors, PointOutsideGivesNone)
{
    const triangulation t = square_ring();
    EXPECT_TRUE(chitri::corridors(t, {1.5, 1.5}, ring_right, 5).empty());
    EXPECT_TRUE(chitri::corridors(t, ring_left, {4, 1}, 5).empty());
}

TEST(Corridors, GridMatchesBruteForceKShortest)
{
    const triangulation t = grid(3);
    const vec2 a{0.7, 0.2};
    const vec2 b{2.3, 2.8};
    const int from = 0;   // cell (0,0) lower-right
    const int to = 17;    // cell (2,2) upper-left
    constexpr int k = 6;
    const auto cs = chitri::corridors(t, a, b, k);
    ASSERT_EQ(cs.size(), static_cast<std::size_t>(k));
    expect_valid(t, cs);

    std::vector<std::vector<int>> every;
    std::vector<int> path{from};
    std::vector<bool> used(t.triangles.size(), false);
    used[from] = true;
    all_simple_paths(t, from, to, path, used, every);
    std::vector<double> costs;
    for (const auto& c : every) costs.push_back(corridor_cost(t, c, a, b));
    std::sort(costs.begin(), costs.end());

    for (int i = 0; i < k; ++i) {
        EXPECT_EQ(cs[i].front(), from);
        EXPECT_EQ(cs[i].back(), to);
        EXPECT_NEAR(corridor_cost(t, cs[i], a, b), costs[i], 1e-9) << "rank " << i;
    }
}
