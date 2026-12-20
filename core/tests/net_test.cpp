#include <gtest/gtest.h>

#include <cmath>
#include <set>

#include "chitri/net.hpp"

namespace {

using chitri::face_role;
using chitri::side_kind;

constexpr double tol = 1e-9;

TEST(TetNet, HasCentreAndThreeFlaps)
{
    const auto net = chitri::make_tet_net(60);
    ASSERT_EQ(net.faces.size(), 4u);
    EXPECT_EQ(net.faces[0].role, face_role::centre);
    for (int f = 1; f < 4; ++f) EXPECT_EQ(net.faces[f].role, face_role::flap);
}

TEST(TetNet, FlatAndFoldedEdgeLengthsMatch)
{
    const double L = 60;
    const auto net = chitri::make_tet_net(L);
    for (const auto& f : net.faces)
        for (int k = 0; k < 3; ++k) {
            const int j = (k + 1) % 3;
            EXPECT_NEAR((f.flat[k] - f.flat[j]).norm(), L, tol);
            EXPECT_NEAR((f.folded[k] - f.folded[j]).norm(), L, tol);
        }
}

TEST(TetNet, FlatFacesAreCounterClockwise)
{
    const auto net = chitri::make_tet_net(60);
    for (const auto& f : net.faces) {
        const chitri::vec2 a = f.flat[1] - f.flat[0];
        const chitri::vec2 b = f.flat[2] - f.flat[0];
        EXPECT_GT(a.x() * b.y() - a.y() * b.x(), 0);
    }
}

TEST(TetNet, FoldedShapeIsRegularTetrahedron)
{
    const double L = 60;
    const auto net = chitri::make_tet_net(L);
    std::vector<chitri::vec3> corners;
    for (const auto& f : net.faces)
        for (const auto& p : f.folded) {
            bool seen = false;
            for (const auto& q : corners) seen = seen || (p - q).norm() < 1e-7;
            if (!seen) corners.push_back(p);
        }
    ASSERT_EQ(corners.size(), 4u);
    for (std::size_t i = 0; i < 4; ++i)
        for (std::size_t j = i + 1; j < 4; ++j) EXPECT_NEAR((corners[i] - corners[j]).norm(), L, 1e-7);
}

TEST(TetNet, FlapsFoldBelowCentre)
{
    const double L = 60;
    const auto net = chitri::make_tet_net(L);
    const double height = L * std::sqrt(2.0 / 3.0);
    for (int f = 1; f < 4; ++f) EXPECT_NEAR(net.faces[f].folded[0].z(), -height, 1e-7);
}

TEST(TetNet, ToFoldedMatchesCorners)
{
    const auto net = chitri::make_tet_net(60);
    for (const auto& f : net.faces)
        for (int k = 0; k < 3; ++k) EXPECT_NEAR((f.to_folded(f.flat[k]) - f.folded[k]).norm(), 0, tol);
}

TEST(TetNet, HingesAreSharedFlatEdges)
{
    const auto net = chitri::make_tet_net(60);
    int hinges = 0;
    for (const auto& f : net.faces)
        for (int k = 0; k < 3; ++k) {
            const auto& s = f.sides[k];
            if (s.kind != side_kind::hinge) continue;
            ++hinges;
            const auto& g = net.faces[s.partner_face];
            EXPECT_EQ(g.sides[s.partner_side].partner_face, f.id);
            EXPECT_EQ(g.sides[s.partner_side].partner_side, k);
            for (double t : {0.0, 0.3, 1.0})
                EXPECT_NEAR((f.side_point(k, t) - g.side_point(s.partner_side, 1 - t)).norm(), 0, tol);
        }
    EXPECT_EQ(hinges, 6);  // three hinges, seen from both faces
    for (int f = 1; f < 4; ++f) {
        ASSERT_TRUE(net.faces[f].hinge_side);
        EXPECT_EQ(net.faces[f].sides[*net.faces[f].hinge_side].partner_face, 0);
    }
}

TEST(TetNet, SeamsPairFlapEdgesThatCloseWhenFolded)
{
    const auto net = chitri::make_tet_net(60);
    ASSERT_EQ(net.seams.size(), 3u);
    std::set<std::pair<int, int>> sides;
    for (const auto& s : net.seams) {
        EXPECT_NE(s.face_a, s.face_b);
        EXPECT_NE(s.face_a, 0);
        EXPECT_NE(s.face_b, 0);
        sides.insert({s.face_a, s.side_a});
        sides.insert({s.face_b, s.side_b});
        const auto& a = net.faces[s.face_a];
        const auto& b = net.faces[s.face_b];
        EXPECT_EQ(a.sides[s.side_a].kind, side_kind::seam);
        EXPECT_EQ(a.sides[s.side_a].partner_face, s.face_b);
        EXPECT_EQ(b.sides[s.side_b].partner_side, s.side_a);
        for (double t : {0.0, 0.25, 0.5, 1.0}) {
            const auto pa = a.to_folded(a.side_point(s.side_a, t));
            const auto pb = b.to_folded(b.side_point(s.side_b, 1 - t));
            EXPECT_NEAR((pa - pb).norm(), 0, 1e-7);
        }
        // apart when flat, except at the shared midpoint end
        EXPECT_GT((a.side_point(s.side_a, 0.5) - b.side_point(s.side_b, 0.5)).norm(), 1);
    }
    EXPECT_EQ(sides.size(), 6u);
}

TEST(TetNet, ScalesWithEdgeLength)
{
    const auto net = chitri::make_tet_net(10);
    EXPECT_NEAR((net.faces[0].flat[0] - net.faces[0].flat[1]).norm(), 10, tol);
}

TEST(TetNet, RejectsNonPositiveEdge)
{
    EXPECT_THROW(chitri::make_tet_net(0), std::invalid_argument);
    EXPECT_THROW(chitri::make_tet_net(-1), std::invalid_argument);
}

}  // namespace
