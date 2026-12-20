#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "chitri/freespace.hpp"

namespace {

using chitri::polygon;
using chitri::region;
using chitri::vec2;

constexpr double tol = 1e-6;

polygon square(double x0, double y0, double x1, double y1) { return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; }

// 10x10 tile minus a centred 2x2 obstacle at margin 0.5
region centred_obstacle()
{
    return chitri::free_region(square(0, 0, 10, 10), {square(4, 4, 6, 6)}, 0.5);
}

double cross(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

double triangle_area(const chitri::triangulation& t, int i)
{
    const auto& v = t.triangles[i];
    return cross(t.vertices[v[1]] - t.vertices[v[0]], t.vertices[v[2]] - t.vertices[v[0]]) / 2;
}

bool triangle_contains(const chitri::triangulation& t, int i, const vec2& p)
{
    const auto& v = t.triangles[i];
    for (int k = 0; k < 3; ++k) {
        const vec2& a = t.vertices[v[k]];
        const vec2& b = t.vertices[v[(k + 1) % 3]];
        if (cross(b - a, p - a) < -1e-9) return false;
    }
    return true;
}

TEST(FreeSpace, CentredObstacleArea)
{
    const auto r = centred_obstacle();
    EXPECT_EQ(r.outer.size(), 1u);
    EXPECT_EQ(r.holes.size(), 1u);
    EXPECT_NEAR(chitri::area(r), 9 * 9 - 3 * 3, tol);
}

TEST(FreeSpace, ContainsGapButNotObstacle)
{
    const auto r = centred_obstacle();
    EXPECT_FALSE(chitri::contains(r, {5, 5}));
    EXPECT_TRUE(chitri::contains(r, {2.5, 5}));
    EXPECT_FALSE(chitri::contains(r, {0.2, 5}));
    EXPECT_TRUE(chitri::contains(r, {0.5, 5}));  // boundary counts
    EXPECT_TRUE(chitri::contains(r, {3.5, 5}));
}

TEST(FreeSpace, SegmentInside)
{
    const auto r = centred_obstacle();
    EXPECT_FALSE(chitri::segment_inside(r, {2, 5}, {8, 5}));
    EXPECT_TRUE(chitri::segment_inside(r, {2, 1}, {2, 9}));
    EXPECT_TRUE(chitri::segment_inside(r, {3.5, 2}, {3.5, 8}));  // along the hole edge
    EXPECT_FALSE(chitri::segment_inside(r, {0.2, 2}, {2, 2}));   // starts outside the tile inset
}

TEST(FreeSpace, ObstacleTouchingTileEdge)
{
    const auto r = chitri::free_region(square(0, 0, 10, 10), {square(4, 0, 6, 2)}, 0.5);
    // 9x9 inset minus the 3x2 notch the grown obstacle bites from it
    EXPECT_NEAR(chitri::area(r), 81 - 6, tol);
    EXPECT_EQ(r.outer.size(), 1u);
    EXPECT_TRUE(r.holes.empty());
    EXPECT_FALSE(chitri::contains(r, {5, 1}));
    EXPECT_TRUE(chitri::contains(r, {5, 3}));
    EXPECT_TRUE(chitri::contains(r, {2, 1}));
    EXPECT_TRUE(chitri::contains(r, {8, 1}));
}

TEST(FreeSpace, CornersOfCentredObstacle)
{
    const auto corners = chitri::free_corners(centred_obstacle());
    ASSERT_EQ(corners.size(), 4u);
    const vec2 centre{5, 5};
    for (const auto& c : corners) {
        const vec2 d = c.pos - centre;
        EXPECT_NEAR(std::abs(d.x()), 1.5, tol);
        EXPECT_NEAR(std::abs(d.y()), 1.5, tol);
        EXPECT_NEAR(c.bisector.norm(), 1, tol);
        const vec2 outward = d.normalized();
        EXPECT_NEAR(c.bisector.dot(outward), 1, tol);
    }
}

TEST(FreeSpace, TileCornersAreNotReflex)
{
    const auto r = chitri::free_region(square(0, 0, 10, 10), {}, 0.5);
    EXPECT_NEAR(chitri::area(r), 81, tol);
    EXPECT_TRUE(chitri::free_corners(r).empty());
}

TEST(FreeSpace, NotchCornersAreReflex)
{
    const auto r = chitri::free_region(square(0, 0, 10, 10), {square(4, 0, 6, 2)}, 0.5);
    const auto corners = chitri::free_corners(r);
    ASSERT_EQ(corners.size(), 2u);
    for (const auto& c : corners) EXPECT_NEAR(c.pos.y(), 2.5, tol);
}

TEST(FreeSpace, TriangulationCoversRegion)
{
    const auto r = centred_obstacle();
    const auto t = chitri::triangulate(r);
    ASSERT_FALSE(t.triangles.empty());
    ASSERT_EQ(t.neighbours.size(), t.triangles.size());
    double sum = 0;
    for (int i = 0; i < static_cast<int>(t.triangles.size()); ++i) {
        const double a = triangle_area(t, i);
        EXPECT_GT(a, 0);  // CCW
        sum += a;
        const auto& v = t.triangles[i];
        const vec2 centroid = (t.vertices[v[0]] + t.vertices[v[1]] + t.vertices[v[2]]) / 3;
        EXPECT_TRUE(chitri::contains(r, centroid));
        EXPECT_FALSE(centroid.x() > 3.5 && centroid.x() < 6.5 && centroid.y() > 3.5 && centroid.y() < 6.5);
    }
    EXPECT_NEAR(sum, chitri::area(r), tol);
}

TEST(FreeSpace, NeighboursShareEdges)
{
    const auto t = chitri::triangulate(centred_obstacle());
    int shared = 0;
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
        for (int k = 0; k < 3; ++k) {
            const int n = t.neighbours[i][k];
            if (n < 0) continue;
            ++shared;
            const int a = t.triangles[i][k];
            const int b = t.triangles[i][(k + 1) % 3];
            const auto& o = t.triangles[n];
            EXPECT_NE(std::find(o.begin(), o.end(), a), o.end());
            EXPECT_NE(std::find(o.begin(), o.end(), b), o.end());
            EXPECT_NE(std::find(t.neighbours[n].begin(), t.neighbours[n].end(), static_cast<int>(i)),
                      t.neighbours[n].end());
        }
    EXPECT_GT(shared, 0);
}

TEST(FreeSpace, BoundaryEdgesHaveNoNeighbour)
{
    const auto r = centred_obstacle();
    const auto t = chitri::triangulate(r);
    int boundary = 0;
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
        for (int k = 0; k < 3; ++k) {
            if (t.neighbours[i][k] >= 0) continue;
            ++boundary;
            const vec2 mid = (t.vertices[t.triangles[i][k]] + t.vertices[t.triangles[i][(k + 1) % 3]]) / 2;
            const bool on_outer = std::abs(mid.x() - 0.5) < tol || std::abs(mid.x() - 9.5) < tol ||
                                  std::abs(mid.y() - 0.5) < tol || std::abs(mid.y() - 9.5) < tol;
            const bool on_hole = std::abs(std::max(std::abs(mid.x() - 5), std::abs(mid.y() - 5)) - 1.5) < tol;
            EXPECT_TRUE(on_outer || on_hole);
        }
    EXPECT_GE(boundary, 8);
}

TEST(FreeSpace, LocateOnSharedEdge)
{
    const auto t = chitri::triangulate(centred_obstacle());
    bool found = false;
    for (std::size_t i = 0; i < t.triangles.size() && !found; ++i)
        for (int k = 0; k < 3 && !found; ++k) {
            if (t.neighbours[i][k] < 0) continue;
            found = true;
            const vec2 mid = (t.vertices[t.triangles[i][k]] + t.vertices[t.triangles[i][(k + 1) % 3]]) / 2;
            const int hit = chitri::locate(t, mid);
            ASSERT_GE(hit, 0);
            EXPECT_TRUE(triangle_contains(t, hit, mid));
        }
    EXPECT_TRUE(found);
}

TEST(FreeSpace, LocateOutsideIsMinusOne)
{
    const auto t = chitri::triangulate(centred_obstacle());
    EXPECT_EQ(chitri::locate(t, {5, 5}), -1);
    EXPECT_EQ(chitri::locate(t, {-3, 4}), -1);
    const int hit = chitri::locate(t, {2, 2});
    ASSERT_GE(hit, 0);
    EXPECT_TRUE(triangle_contains(t, hit, {2, 2}));
}

}  // namespace
