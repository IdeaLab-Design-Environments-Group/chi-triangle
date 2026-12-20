#include <gtest/gtest.h>

#include <cmath>

#include "chitri/field.hpp"

namespace {

double tri_area(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F, int t)
{
    const Eigen::Vector2d a = V.row(F(t, 0)).head<2>();
    const Eigen::Vector2d b = V.row(F(t, 1)).head<2>();
    const Eigen::Vector2d c = V.row(F(t, 2)).head<2>();
    const Eigen::Vector2d e1 = b - a;
    const Eigen::Vector2d e2 = c - a;
    return 0.5 * (e1.x() * e2.y() - e1.y() * e2.x());
}

// angle of d against the nearest of +-u, +-v, in [0, pi/4]
double cross_angle(const Eigen::Vector2d& u, const Eigen::Vector2d& d)
{
    double a = std::fmod(std::abs(std::atan2(u.x() * d.y() - u.y() * d.x(), u.dot(d))), M_PI / 2);
    return std::min(a, M_PI / 2 - a);
}

chitri::vec2 hinge_normal(const chitri::face& f, int side)
{
    const chitri::vec2 d = (f.flat[(side + 1) % 3] - f.flat[side]).normalized();
    return {-d.y(), d.x()};
}

TEST(Subdivide, QuadruplesTrianglesAndKeepsArea)
{
    const auto net = chitri::make_tet_net(60);
    const auto m = chitri::subdivide_face(net.faces[1], 3);
    ASSERT_EQ(m.F.rows(), 64);
    double area = 0;
    for (int t = 0; t < m.F.rows(); ++t) {
        EXPECT_GT(tri_area(m.V, m.F, t), 0);
        area += tri_area(m.V, m.F, t);
    }
    EXPECT_NEAR(area, std::sqrt(3.0) / 4 * 60 * 60, 1e-6);
    EXPECT_NEAR(m.V.col(2).cwiseAbs().maxCoeff(), 0, 1e-12);
}

TEST(Field, DirectionsAreUnitAndOrthogonal)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    for (const auto& f : net.faces) {
        const auto field = chitri::compute_field(f, p);
        ASSERT_EQ(field.dirs.rows(), field.mesh.F.rows());
        for (int t = 0; t < field.dirs.rows(); ++t) {
            const Eigen::Vector2d u = field.dirs.row(t).segment<2>(0);
            const Eigen::Vector2d v = field.dirs.row(t).segment<2>(2);
            EXPECT_NEAR(u.norm(), 1, 1e-9);
            EXPECT_NEAR(v.norm(), 1, 1e-9);
            EXPECT_NEAR(u.dot(v), 0, 1e-6);
        }
    }
}

TEST(Field, FlapFieldIsPerpendicularToItsHinge)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    for (int fi = 1; fi < 4; ++fi) {
        const auto& f = net.faces[fi];
        const auto field = chitri::compute_field(f, p);
        EXPECT_FALSE(field.aligned_triangles.empty());
        const chitri::vec2 n = hinge_normal(f, *f.hinge_side);
        for (int t = 0; t < field.dirs.rows(); ++t)
            EXPECT_LT(cross_angle(field.dirs.row(t).segment<2>(0), n), 2 * M_PI / 180);
    }
}

TEST(Field, CentreFieldLeansToEachHingeNearIt)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto& c = net.faces[0];
    const auto field = chitri::compute_field(c, p);
    for (int s = 0; s < 3; ++s) {
        const chitri::vec2 mid = c.side_point(s, 0.5) + 0.5 * hinge_normal(c, s);
        const int t = chitri::locate(field.mesh, mid);
        EXPECT_LT(cross_angle(field.dirs.row(t).segment<2>(0), hinge_normal(c, s)), 15 * M_PI / 180)
            << "side " << s;
    }
}

TEST(Field, FieldAngleMeasuresAgainstNearestDirection)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto& f = net.faces[1];
    const auto field = chitri::compute_field(f, p);
    const chitri::vec2 centre = (f.flat[0] + f.flat[1] + f.flat[2]) / 3;
    const int t = chitri::locate(field.mesh, centre);
    const chitri::vec2 u = field.dirs.row(t).segment<2>(0);
    const chitri::vec2 v = field.dirs.row(t).segment<2>(2);
    EXPECT_NEAR(chitri::field_angle(field, centre, u), 0, 1e-9);
    EXPECT_NEAR(chitri::field_angle(field, centre, -v), 0, 1e-9);
    EXPECT_NEAR(chitri::field_angle(field, centre, (u + v).normalized()), M_PI / 4, 1e-6);
}

TEST(Field, LocateFindsContainingTriangle)
{
    const auto net = chitri::make_tet_net(60);
    const auto m = chitri::subdivide_face(net.faces[0], 2);
    for (int t = 0; t < m.F.rows(); ++t) {
        const chitri::vec2 c = (m.V.row(m.F(t, 0)) + m.V.row(m.F(t, 1)) + m.V.row(m.F(t, 2))).head<2>() / 3;
        EXPECT_EQ(chitri::locate(m, c), t);
    }
}

}  // namespace
