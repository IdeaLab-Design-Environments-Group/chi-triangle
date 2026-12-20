#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <set>
#include <string>

#include <Eigen/Geometry>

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

TEST(TetNet, FlapsHangFromTheCentreAndFoldInIdOrder)
{
    const auto net = chitri::make_tet_net(60);
    EXPECT_EQ(net.faces[0].parent, -1);
    EXPECT_FALSE(net.faces[0].hinge_side);
    for (int f = 1; f < 4; ++f) EXPECT_EQ(net.faces[f].parent, 0);
    ASSERT_EQ(net.hinges.size(), 3u);
    for (const auto& h : net.hinges) {
        EXPECT_EQ(h.parent, 0);
        EXPECT_EQ(h.child_side, 1);
        EXPECT_EQ(net.faces[0].sides[h.parent_side].partner_face, h.child);
    }
    EXPECT_EQ(net.fold_order, (std::vector<int>{1, 2, 3}));
    EXPECT_EQ(net.closing_fold(1, 2), 2);
    EXPECT_EQ(net.closing_fold(3, 1), 3);
    EXPECT_EQ(net.closing_fold(0, 2), 2);
}

// The layout and poses the tetrahedron always had: one big triangle, flaps turned down about their hinges.
TEST(TetNet, KeepsItsLayoutAndPoses)
{
    const double L = 60;
    const auto net = chitri::make_tet_net(L);
    const std::array<chitri::vec2, 3> big{chitri::vec2{0, 0}, chitri::vec2{2 * L, 0}, chitri::vec2{L, std::sqrt(3.0) * L}};
    std::array<chitri::vec2, 3> mid;
    for (int i = 0; i < 3; ++i) mid[i] = (big[i] + big[(i + 1) % 3]) / 2;
    for (int k = 0; k < 3; ++k) EXPECT_NEAR((net.faces[0].flat[k] - mid[k]).norm(), 0, tol);
    EXPECT_TRUE(net.faces[0].rotation.isIdentity(0));
    EXPECT_EQ(net.faces[0].offset, chitri::vec3::Zero());
    const double angle = -(M_PI - std::acos(1.0 / 3.0));
    for (int i = 0; i < 3; ++i) {
        const auto& f = net.faces[1 + i];
        const int prev = (i + 2) % 3;
        EXPECT_NEAR((f.flat[0] - big[i]).norm(), 0, tol);
        EXPECT_NEAR((f.flat[1] - mid[i]).norm(), 0, tol);
        EXPECT_NEAR((f.flat[2] - mid[prev]).norm(), 0, tol);
        const chitri::vec3 a{mid[i].x(), mid[i].y(), 0};
        const chitri::vec3 axis = chitri::vec3{mid[prev].x() - a.x(), mid[prev].y() - a.y(), 0}.normalized();
        const Eigen::Matrix3d r = Eigen::AngleAxisd{angle, axis}.toRotationMatrix();
        EXPECT_NEAR((f.rotation - r).norm(), 0, tol);
        EXPECT_NEAR((f.offset - (a - r * a)).norm(), 0, tol);
        EXPECT_NEAR(f.fold_angle, angle, tol);
        EXPECT_EQ(f.sides[0].kind, side_kind::seam);
        EXPECT_EQ(f.sides[0].partner_face, 1 + (i + 1) % 3);
        EXPECT_EQ(f.sides[2].partner_face, 1 + prev);
    }
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(net.seams[i].face_a, 1 + i);
        EXPECT_EQ(net.seams[i].side_a, 0);
        EXPECT_EQ(net.seams[i].face_b, 1 + (i + 1) % 3);
        EXPECT_EQ(net.seams[i].side_b, 2);
    }
}

std::string data_path(const std::string& name) { return std::string{CHITRI_TEST_DATA_DIR} + "/" + name; }

std::string write_obj(const std::string& name, const std::string& text)
{
    const std::string path = testing::TempDir() + name;
    std::ofstream{path} << text;
    return path;
}

// Pose of a face at fold fraction t: its parent's pose, then a turn about its own hinge line.
Eigen::Isometry3d pose_at(const chitri::net& net, int f, double t)
{
    const auto& face = net.faces[f];
    if (face.parent < 0) return Eigen::Isometry3d::Identity();
    const int s = *face.hinge_side;
    const chitri::vec2 a2 = face.flat[s];
    const chitri::vec2 b2 = face.flat[(s + 1) % face.corners()];
    const chitri::vec3 a{a2.x(), a2.y(), 0};
    const chitri::vec3 axis = chitri::vec3{b2.x() - a2.x(), b2.y() - a2.y(), 0}.normalized();
    Eigen::Isometry3d turn = Eigen::Isometry3d::Identity();
    turn.linear() = Eigen::AngleAxisd{t * face.fold_angle, axis}.toRotationMatrix();
    turn.translation() = a - turn.linear() * a;
    return pose_at(net, face.parent, t) * turn;
}

double cross2(const chitri::vec2& a, const chitri::vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

// Convex polygons overlap unless some edge of either separates them; touching is allowed.
bool overlaps(const chitri::face& a, const chitri::face& b)
{
    const auto separated = [](const chitri::face& x, const chitri::face& y) {
        for (int k = 0; k < x.corners(); ++k) {
            const chitri::vec2 e = x.flat[(k + 1) % x.corners()] - x.flat[k];
            bool all_out = true;
            for (const auto& q : y.flat) all_out = all_out && cross2(e, q - x.flat[k]) <= 1e-9;
            if (all_out) return true;
        }
        return false;
    };
    return !separated(a, b) && !separated(b, a);
}

void expect_consistent_net(const chitri::net& net)
{
    for (const auto& f : net.faces) {
        const int n = f.corners();
        ASSERT_EQ(f.folded.size(), f.flat.size());
        ASSERT_EQ(f.sides.size(), f.flat.size());
        for (int k = 0; k < n; ++k) {
            const int j = (k + 1) % n;
            EXPECT_NEAR((f.flat[k] - f.flat[j]).norm(), (f.folded[k] - f.folded[j]).norm(), 1e-7);
            EXPECT_GT(cross2(f.flat[j] - f.flat[k], f.flat[(j + 1) % n] - f.flat[j]), 0) << "face " << f.id;
            EXPECT_NEAR((f.to_folded(f.flat[k]) - f.folded[k]).norm(), 0, 1e-7);
            const auto& s = f.sides[k];
            EXPECT_EQ(net.faces[s.partner_face].sides[s.partner_side].partner_face, f.id);
            EXPECT_EQ(net.faces[s.partner_face].sides[s.partner_side].partner_side, k);
        }
        const Eigen::Isometry3d pose = pose_at(net, f.id, 1);
        EXPECT_NEAR((pose.linear() - f.rotation).norm(), 0, 1e-9) << "face " << f.id;
        EXPECT_NEAR((pose.translation() - f.offset).norm(), 0, 1e-7) << "face " << f.id;
    }
    // a fold carries the subtree, so every face folds before its parent
    std::vector<int> when(net.faces.size(), static_cast<int>(net.faces.size()));
    for (std::size_t i = 0; i < net.fold_order.size(); ++i) when[net.fold_order[i]] = static_cast<int>(i);
    EXPECT_EQ(net.fold_order.size() + 1, net.faces.size());
    for (const auto& f : net.faces)
        if (f.parent >= 0) EXPECT_LT(when[f.id], when[f.parent]) << "face " << f.id;
    for (const auto& s : net.seams) {
        const auto& a = net.faces[s.face_a];
        const auto& b = net.faces[s.face_b];
        for (double t : {0.0, 0.5, 1.0})
            EXPECT_NEAR((a.to_folded(a.side_point(s.side_a, t)) - b.to_folded(b.side_point(s.side_b, 1 - t))).norm(), 0, 1e-7);
    }
    for (std::size_t i = 0; i < net.faces.size(); ++i)
        for (std::size_t j = i + 1; j < net.faces.size(); ++j)
            EXPECT_FALSE(overlaps(net.faces[i], net.faces[j])) << i << " " << j;
}

TEST(TetNet, IsConsistent) { expect_consistent_net(chitri::make_tet_net(60)); }

TEST(ObjNet, CubeUnfoldsIntoSixTiles)
{
    const auto net = chitri::load_obj_net(data_path("cube.obj"));
    ASSERT_EQ(net.faces.size(), 6u);
    EXPECT_EQ(net.hinges.size(), 5u);
    EXPECT_EQ(net.seams.size(), 7u);
    EXPECT_EQ(net.faces[0].role, face_role::centre);
    EXPECT_EQ(net.faces[0].parent, -1);
    for (std::size_t f = 1; f < net.faces.size(); ++f) {
        EXPECT_EQ(net.faces[f].role, face_role::flap);
        ASSERT_TRUE(net.faces[f].hinge_side);
        EXPECT_EQ(net.faces[f].sides[*net.faces[f].hinge_side].partner_face, net.faces[f].parent);
        EXPECT_NEAR(std::abs(net.faces[f].fold_angle), M_PI / 2, 1e-9);
    }
    for (const auto& f : net.faces) {
        ASSERT_EQ(f.corners(), 4);
        for (int k = 0; k < 4; ++k) EXPECT_NEAR(f.side_length(k), 60, 1e-9);
    }
    expect_consistent_net(net);
}

TEST(ObjNet, CubeRootLiesFlatAndTopsFaceOutward)
{
    const auto net = chitri::load_obj_net(data_path("cube.obj"));
    const auto& root = net.faces[0];
    EXPECT_TRUE(root.rotation.isIdentity(1e-12));
    EXPECT_NEAR(root.offset.norm(), 0, 1e-12);
    for (const auto& p : root.folded) EXPECT_NEAR(p.z(), 0, 1e-9);
    chitri::vec3 solid = chitri::vec3::Zero();
    int count = 0;
    for (const auto& f : net.faces)
        for (const auto& p : f.folded) {
            solid += p;
            ++count;
        }
    solid /= count;
    for (const auto& f : net.faces) {
        const chitri::vec3 normal = f.rotation * chitri::vec3::UnitZ();
        EXPECT_GT(normal.dot(f.to_folded(f.centroid()) - solid), 0) << "face " << f.id;
    }
}

TEST(ObjNet, ScaleMultipliesLengths)
{
    const auto net = chitri::load_obj_net(data_path("cube.obj"), 0.5);
    for (const auto& f : net.faces)
        for (int k = 0; k < f.corners(); ++k) EXPECT_NEAR(f.side_length(k), 30, 1e-9);
}

TEST(ObjNet, ClosingFoldIsTheLastFoldBetweenTwoFaces)
{
    const auto net = chitri::load_obj_net(data_path("cube.obj"));
    for (const auto& s : net.seams) {
        const int c = net.closing_fold(s.face_a, s.face_b);
        EXPECT_NE(c, 0);
        EXPECT_NE(net.in_subtree(s.face_a, c), net.in_subtree(s.face_b, c));
    }
    for (const auto& h : net.hinges) EXPECT_EQ(net.closing_fold(h.parent, h.child), h.child);
}

TEST(ObjNet, ParsesNegativeIndicesAndSlashedTokens)
{
    const std::string path = write_obj("tet_slashes.obj",
                                       "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvt 0 0\nvn 0 0 1\n"
                                       "f 1/1/1 3/1/1 2/1/1\nf 1//1 2//1 4//1\nf -3 -2 -1\nf 1 4 3\n");
    const auto net = chitri::load_obj_net(path, 60);
    EXPECT_EQ(net.faces.size(), 4u);
    expect_consistent_net(net);
}

TEST(ObjNet, RejectsBadFiles)
{
    EXPECT_THROW(chitri::load_obj_net(testing::TempDir() + "no_such_file.obj"), std::runtime_error);
    EXPECT_THROW(chitri::load_obj_net(write_obj("bad_number.obj", "v 0 0 x\n")), std::runtime_error);
    EXPECT_THROW(chitri::load_obj_net(write_obj("bad_index.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9\n")),
                 std::runtime_error);
    EXPECT_THROW(chitri::load_obj_net(write_obj("two_corners.obj", "v 0 0 0\nv 1 0 0\nf 1 2\n")), std::runtime_error);
    EXPECT_THROW(chitri::load_obj_net(write_obj("no_faces.obj", "v 0 0 0\n")), std::runtime_error);
    // one triangle has no partner for any edge
    EXPECT_THROW(chitri::load_obj_net(write_obj("open.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")),
                 std::runtime_error);
    // the tetrahedron with every face turned inward
    EXPECT_THROW(chitri::load_obj_net(write_obj("inward.obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
                                                              "f 1 2 3\nf 1 4 2\nf 1 3 4\nf 2 4 3\n")),
                 std::runtime_error);
    EXPECT_THROW(chitri::load_obj_net(data_path("cube.obj"), 0), std::runtime_error);
}

TEST(ObjNet, RejectsOverlappingUnfolding)
{
    try {
        chitri::load_obj_net(data_path("overlap.obj"));
        FAIL() << "expected an overlap";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string{e.what()}.find("overlap"), std::string::npos) << e.what();
    }
}

}  // namespace
