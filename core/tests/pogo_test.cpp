#include <gtest/gtest.h>

#include <cmath>
#include <set>

#include <Eigen/Geometry>

#include "chitri/pogo.hpp"

namespace {

double dist_to_side(const chitri::face& f, int side, const chitri::vec2& p)
{
    const chitri::vec2 a = f.flat[side];
    const chitri::vec2 d = (f.flat[(side + 1) % 3] - a).normalized();
    const chitri::vec2 r = p - a;
    return std::abs(d.x() * r.y() - d.y() * r.x());
}

bool inside(const chitri::face& f, const chitri::vec2& p)
{
    for (int k = 0; k < 3; ++k) {
        const chitri::vec2 e = f.flat[(k + 1) % 3] - f.flat[k];
        const chitri::vec2 r = p - f.flat[k];
        if (e.x() * r.y() - e.y() * r.x() < -1e-9) return false;
    }
    return true;
}

TEST(Pogo, WithNoAngleLimitEverySeamGetsBothOrientationsAtPitch)
{
    chitri::params p;
    p.pogoMaxAxisAngle = M_PI / 2;
    const auto net = chitri::make_tet_net(p.L);
    const auto pairs = chitri::pogo_candidates(net, p);
    const int per_side = static_cast<int>(std::floor((p.L - 2 * p.pogoCornerInset) / p.pogoPitch)) + 1;
    for (int s = 0; s < 3; ++s) {
        std::vector<chitri::pogo_pair> on;
        for (const auto& q : pairs)
            if (q.seam == s && q.pin_face == net.seams[s].face_a) on.push_back(q);
        ASSERT_EQ(static_cast<int>(on.size()), per_side) << "seam " << s;
        for (std::size_t i = 1; i < on.size(); ++i)
            EXPECT_NEAR((on[i].pin - on[i - 1].pin).norm(), p.pogoPitch, 1e-9);
    }
    EXPECT_EQ(static_cast<int>(pairs.size()), 6 * per_side);
}

TEST(Pogo, PinAndPadMeetWhenFolded)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    for (const auto& q : chitri::pogo_candidates(net, p)) {
        const auto& pin_face = net.faces[q.pin_face];
        const auto& pad_face = net.faces[q.pad_face];
        EXPECT_NEAR((pad_face.to_folded(q.pad) - q.meet).norm(), 0, 1e-9);
        // the meet point lies on the pin axis
        const chitri::vec3 tip = q.meet - pin_face.to_folded(q.pin);
        EXPECT_NEAR(tip.normalized().cross(chitri::folded_normal(pin_face)).norm(), 0, 1e-9);
        EXPECT_TRUE(inside(pad_face, q.pad));
        EXPECT_TRUE(inside(pin_face, q.pin));
        EXPECT_GT((q.pin - q.pad).norm(), 1.0);  // apart in the flat state
    }
}

TEST(Pogo, PinsSitOnLaterFlapAndOnAxis)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto pairs = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(pairs.empty());
    for (const auto& q : pairs) {
        EXPECT_GT(q.pin_face, q.pad_face);
        EXPECT_LE(q.axis_angle, p.pogoMaxAxisAngle);
        const auto& s = net.seams[q.seam];
        const int side = q.pin_face == s.face_a ? s.side_a : s.side_b;
        EXPECT_NEAR(dist_to_side(net.faces[q.pin_face], side, q.pin), p.pogoPinSetback, 1e-9);
    }
}

TEST(Pogo, TighterAngleLimitKeepsFewerPairs)
{
    chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto loose = chitri::pogo_candidates(net, p).size();
    p.pogoMaxAxisAngle = 8 * M_PI / 180;
    const auto tight = chitri::pogo_candidates(net, p).size();
    EXPECT_GT(tight, 0u);
    EXPECT_LT(tight, loose);
}

TEST(Pogo, WideAngleLimitAlsoAcceptsReversedPins)
{
    chitri::params p;
    p.pogoMaxAxisAngle = M_PI / 2;
    const auto net = chitri::make_tet_net(p.L);
    std::set<int> pin_faces_on_seam0;
    for (const auto& q : chitri::pogo_candidates(net, p))
        if (q.seam == 0) pin_faces_on_seam0.insert(q.pin_face);
    EXPECT_EQ(pin_faces_on_seam0.size(), 2u);
}

TEST(Pogo, ShortSeamHasNoRoom)
{
    chitri::params p;
    p.L = 10;
    p.pogoCornerInset = 6;
    EXPECT_TRUE(chitri::pogo_candidates(chitri::make_tet_net(p.L), p).empty());
}

}  // namespace
