#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "chitri/lanes.hpp"

namespace {

double nearest_spacing_median(const std::vector<chitri::vec2>& pts)
{
    std::vector<double> d;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t j = 0; j < pts.size(); ++j)
            if (i != j) best = std::min(best, (pts[i] - pts[j]).norm());
        d.push_back(best);
    }
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
    return d[d.size() / 2];
}

double tile_area(const chitri::face& f)
{
    const chitri::vec2 a = f.flat[1] - f.flat[0];
    const chitri::vec2 b = f.flat[2] - f.flat[0];
    return 0.5 * std::abs(a.x() * b.y() - a.y() * b.x());
}

class LanesOnEveryFace : public ::testing::TestWithParam<int> {
protected:
    chitri::params p;
    chitri::tet_net net{chitri::make_tet_net(p.L)};
};

TEST_P(LanesOnEveryFace, HolesKeepClearOfTileEdges)
{
    const auto& f = net.faces[GetParam()];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    ASSERT_FALSE(lanes.holes.empty());
    for (const auto& h : lanes.holes) EXPECT_GE(chitri::distance_to_edge(f, h), p.holeEdgeClearance - 1e-9);
}

TEST_P(LanesOnEveryFace, HolesSitAboutOnePitchApart)
{
    const auto& f = net.faces[GetParam()];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    EXPECT_NEAR(nearest_spacing_median(lanes.holes), p.wire_pitch(), 0.15 * p.wire_pitch());
    for (std::size_t i = 0; i < lanes.holes.size(); ++i)
        for (std::size_t j = i + 1; j < lanes.holes.size(); ++j)
            EXPECT_GT((lanes.holes[i] - lanes.holes[j]).norm(), 0.4 * p.wire_pitch());
}

TEST_P(LanesOnEveryFace, HoleCountMatchesAreaOverPitchSquared)
{
    const auto& f = net.faces[GetParam()];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    // inset triangle: the inradius shrinks by the clearance
    const double inradius = p.L / (2 * std::sqrt(3.0));
    const double scale = (inradius - p.holeEdgeClearance) / inradius;
    const double expected = tile_area(f) * scale * scale / (p.wire_pitch() * p.wire_pitch());
    EXPECT_NEAR(static_cast<double>(lanes.holes.size()), expected, 0.3 * expected);
}

TEST_P(LanesOnEveryFace, HingeEndsLieOnHingeSides)
{
    const auto& f = net.faces[GetParam()];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    ASSERT_FALSE(lanes.hinge_ends.empty());
    ASSERT_EQ(lanes.hinge_ends.size(), lanes.hinge_end_sides.size());
    for (std::size_t i = 0; i < lanes.hinge_ends.size(); ++i) {
        const int s = lanes.hinge_end_sides[i];
        EXPECT_EQ(f.sides[s].kind, chitri::side_kind::hinge);
        const chitri::vec2 a = f.flat[s];
        const chitri::vec2 d = (f.flat[(s + 1) % 3] - a).normalized();
        const chitri::vec2 r = lanes.hinge_ends[i] - a;
        EXPECT_NEAR(d.x() * r.y() - d.y() * r.x(), 0, 1e-6);
    }
}

TEST_P(LanesOnEveryFace, LanesHaveBothFamilies)
{
    const auto& f = net.faces[GetParam()];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    bool fam[2]{};
    for (const auto& l : lanes.lanes) {
        ASSERT_GE(l.points.size(), 2u);
        fam[l.family] = true;
    }
    EXPECT_TRUE(fam[0]);
    EXPECT_TRUE(fam[1]);
}

INSTANTIATE_TEST_SUITE_P(Faces, LanesOnEveryFace, ::testing::Values(0, 1, 2, 3));

TEST(Lanes, FlapLanesRunAlongAndAcrossHinge)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto& f = net.faces[1];
    const auto lanes = chitri::build_lanes(f, chitri::compute_field(f, p), p);
    EXPECT_EQ(lanes.method, chitri::lane_method::integrated) << lanes.note;
    const int s = *f.hinge_side;
    const chitri::vec2 d = (f.flat[(s + 1) % 3] - f.flat[s]).normalized();
    for (const auto& l : lanes.lanes) {
        const chitri::vec2 dir = (l.points.back() - l.points.front()).normalized();
        const double c = std::abs(dir.dot(d));
        EXPECT_TRUE(c > std::cos(5 * M_PI / 180) || c < std::sin(5 * M_PI / 180));
    }
}

TEST(Lanes, LatticeFallbackIsExactAtPitch)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto& f = net.faces[0];
    const auto lattice = chitri::build_lattice(f, chitri::compute_field(f, p), p);
    EXPECT_EQ(lattice.method, chitri::lane_method::lattice_fallback);
    EXPECT_NEAR(nearest_spacing_median(lattice.holes), p.wire_pitch(), 1e-9);
    for (const auto& h : lattice.holes) EXPECT_GE(chitri::distance_to_edge(f, h), p.holeEdgeClearance - 1e-9);
    EXPECT_FALSE(lattice.hinge_ends.empty());
}

TEST(Lanes, DistanceToEdge)
{
    const auto net = chitri::make_tet_net(60);
    const auto& f = net.faces[0];
    const chitri::vec2 c = (f.flat[0] + f.flat[1] + f.flat[2]) / 3;
    EXPECT_NEAR(chitri::distance_to_edge(f, c), 60 / (2 * std::sqrt(3.0)), 1e-9);
    EXPECT_NEAR(chitri::distance_to_edge(f, f.flat[0]), 0, 1e-12);
}

}  // namespace
