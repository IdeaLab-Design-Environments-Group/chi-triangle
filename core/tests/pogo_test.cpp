#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "chitri/pogo.hpp"

namespace {

using chitri::vec2;

double dist_to_side(const chitri::face& f, int side, const vec2& p)
{
    const vec2 a = f.flat[side];
    const vec2 d = (f.flat[(side + 1) % f.corners()] - a).normalized();
    const vec2 r = p - a;
    return std::abs(d.x() * r.y() - d.y() * r.x());
}

bool inside(const chitri::face& f, const vec2& p)
{
    for (int k = 0; k < f.corners(); ++k) {
        const vec2 e = f.flat[(k + 1) % f.corners()] - f.flat[k];
        const vec2 r = p - f.flat[k];
        if (e.x() * r.y() - e.y() * r.x() < -1e-9) return false;
    }
    return true;
}

double cross2(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

chitri::params any_angle()
{
    chitri::params p;
    p.pogoMaxAxisAngle = M_PI / 2;
    return p;
}

TEST(Pogo, HousingGrowsOnePitchPerPin)
{
    const chitri::params p;
    EXPECT_NEAR(chitri::pogo_housing_length(2, p), p.pogoPitch + 2 * p.pogoHousingEnd, 1e-12);
    EXPECT_NEAR(chitri::pogo_housing_length(5, p) - chitri::pogo_housing_length(4, p), p.pogoPitch, 1e-12);
}

// MPM-VB0-102 to -105 drawings: flange 18.90 to 26.40, magnets 11.00 to 18.50 apart.
TEST(Pogo, DefaultsMatchTheEdacDrawings)
{
    const chitri::params p;
    EXPECT_NEAR(chitri::pogo_housing_length(2, p), 18.9, 1e-9);
    EXPECT_NEAR(chitri::pogo_housing_length(5, p), 26.4, 1e-9);
    EXPECT_NEAR(p.pogoPitch + 2 * p.pogoMagnetOffset, 11.0, 1e-9);
    EXPECT_NEAR(4 * p.pogoPitch + 2 * p.pogoMagnetOffset, 18.5, 1e-9);
}

TEST(Pogo, EachJointUsesItsOwnPinCount)
{
    auto p = any_angle();
    p.pogoPins = {2, 3, 5, 4, 2, 3};
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    for (int s = 0; s < 6; ++s) {
        int on_seam = 0;
        for (const auto& c : set.connectors) {
            if (c.seam != s) continue;
            ++on_seam;
            ASSERT_EQ(c.pins, p.pogoPins[s]);
            ASSERT_EQ(static_cast<int>(c.pairs.size()), c.pins);
            for (int k = 0; k < c.pins; ++k) {
                const auto& q = set.pairs[c.pairs[k]];
                EXPECT_EQ(q.connector, &c - set.connectors.data());
                EXPECT_EQ(q.index, k);
                EXPECT_NEAR(cross2(q.pin - c.male_centre, c.male_dir), 0, 1e-9);  // on the pin row
                if (k > 0) EXPECT_NEAR((q.pin - set.pairs[c.pairs[k - 1]].pin).norm(), p.pogoPitch, 1e-9);
            }
        }
        EXPECT_GT(on_seam, 0) << "seam " << s;
    }
}

TEST(Pogo, HousingsOnASeamDoNotOverlap)
{
    auto p = any_angle();
    p.pogoPins = {5, 4, 3, 5, 4, 3};
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    for (std::size_t i = 0; i < set.connectors.size(); ++i)
        for (std::size_t j = i + 1; j < set.connectors.size(); ++j) {
            const auto& a = set.connectors[i];
            const auto& b = set.connectors[j];
            if (a.seam != b.seam || a.pin_face != b.pin_face) continue;
            EXPECT_GE((a.male_centre - b.male_centre).norm(), a.length + p.pogoConnectorGap - 1e-9);
        }
}

TEST(Pogo, ConnectorKeptOnlyIfEveryPinPasses)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(set.connectors.empty());
    std::size_t pins = 0;
    for (const auto& c : set.connectors) {
        pins += c.pairs.size();
        for (const int i : c.pairs) EXPECT_LE(set.pairs[i].axis_angle, p.pogoMaxAxisAngle);
    }
    EXPECT_EQ(pins, set.pairs.size());
}

// Like a test clip: the male housing faces the pad tile, and pins press straight down onto pads.
TEST(Pogo, PinPressesStraightOntoItsPad)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(set.pairs.empty());
    for (const auto& q : set.pairs) {
        const auto& pin_face = net.faces[q.pin_face];
        const auto& pad_face = net.faces[q.pad_face];
        EXPECT_NEAR((pad_face.to_folded(q.pad) - q.meet).norm(), 0, 1e-9);
        const chitri::vec3 axis = q.base - q.meet;
        EXPECT_NEAR(axis.norm(), p.pogoStandoff, 1e-9);
        // along the pad tile's normal, on its inner (tulle) side
        EXPECT_NEAR(axis.normalized().dot(-chitri::folded_normal(pad_face)), 1, 1e-9);
        // the riser stands on the pin tile's inner side, from q.pin up to the housing face
        EXPECT_GT(q.riser, 0);
        EXPECT_NEAR((pin_face.to_folded(q.pin) - q.riser * chitri::folded_normal(pin_face) - q.base).norm(), 0, 1e-9);
        EXPECT_TRUE(inside(pad_face, q.pad));
        EXPECT_TRUE(inside(pin_face, q.pin));
    }
}

TEST(Pogo, FemaleHousingLiesNextToItsJoint)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(set.connectors.empty());
    const auto g = chitri::pogo_geometry(std::acos(1.0 / 3.0), p);
    EXPECT_GE(g.pad_setback, p.pogoHousingWidth / 2);  // the housing stays on its tile
    const auto joints = chitri::net_joints(net);
    for (const auto& c : set.connectors) {
        const auto& s = joints[c.seam];
        const int side = c.pad_face == s.face_a ? s.side_a : s.side_b;
        EXPECT_NEAR(dist_to_side(net.faces[c.pad_face], side, c.female_centre), g.pad_setback, 1e-9);
        EXPECT_TRUE(inside(net.faces[c.pin_face], c.male_centre));
    }
}

// The closing flap turns about a hinge in its own plane, so its pads move along its normal:
// straight onto fixed pins. Pins riding on the closing flap sweep sideways and close less of the joint.
TEST(Pogo, PadsOnTheClosingFlapMeetFixedPinsHeadOn)
{
    chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(set.pairs.empty());
    for (const auto& q : set.pairs) {
        EXPECT_GT(q.pad_face, q.pin_face);
        EXPECT_LT(q.axis_angle, 1e-6);
    }
    p.pogoMaxAxisAngle = M_PI / 2;
    for (const auto& q : chitri::pogo_candidates(net, p).pairs) EXPECT_GT(q.pad_face, q.pin_face);
}

TEST(Pogo, CoversPointsInsideHousingOnly)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    ASSERT_FALSE(set.connectors.empty());
    const auto& c = set.connectors.front();
    const vec2 side{-c.male_dir.y(), c.male_dir.x()};
    EXPECT_TRUE(chitri::pogo_covers(c, c.pin_face, c.male_centre, 0, p));
    EXPECT_TRUE(chitri::pogo_covers(c, c.pad_face, c.female_centre, 0, p));
    EXPECT_FALSE(chitri::pogo_covers(c, c.pad_face, c.male_centre + 50 * side, 0, p));
    const vec2 end = c.male_centre + c.male_dir * (c.length / 2 + 0.4);
    EXPECT_FALSE(chitri::pogo_covers(c, c.pin_face, end, 0, p));
    EXPECT_TRUE(chitri::pogo_covers(c, c.pin_face, end, 0.5, p));
}

TEST(Pogo, ShortSeamHasNoRoom)
{
    chitri::params p;
    p.L = 10;
    EXPECT_TRUE(chitri::pogo_candidates(chitri::make_tet_net(p.L), p).connectors.empty());
}

TEST(PogoParams, PinCountsRoundTripAndRejectOutOfRange)
{
    chitri::params p;
    p.pogoPins = {2, 4, 5, 3, 2, 5};
    const nlohmann::json j = p;
    EXPECT_EQ(j.at("pogoPins"), nlohmann::json::array({2, 4, 5, 3, 2, 5}));
    EXPECT_EQ(j.get<chitri::params>().pogoPins, p.pogoPins);
    EXPECT_THROW((nlohmann::json{{"pogoPins", {2, 6, 3, 2, 2, 2}}}.get<chitri::params>()), std::invalid_argument);
    EXPECT_THROW((nlohmann::json{{"pogoPins", {1, 2, 3, 2, 2, 2}}}.get<chitri::params>()), std::invalid_argument);
    EXPECT_THROW((nlohmann::json{{"pogoPins", {2, 2, 2}}}.get<chitri::params>()), std::exception);
}

}  // namespace

namespace {

chitri::pogo_connector box_at(int face, const chitri::vec2& centre, const chitri::vec2& dir)
{
    chitri::pogo_connector c;
    c.pins = 2;
    c.pin_face = face;
    c.pad_face = face + 10;
    c.male_centre = centre;
    c.male_dir = dir.normalized();
    c.female_centre = centre;
    c.female_dir = dir.normalized();
    c.length = 10;
    return c;
}

TEST(PogoOverlap, CrossingHousingsOverlapEvenWithNoCornerInside)
{
    chitri::params p;
    p.pogoHousingWidth = 2;
    const auto a = box_at(1, {0, 0}, {1, 0});
    EXPECT_TRUE(chitri::pogo_overlap(a, box_at(1, {0, 0}, {0, 1}), p));         // a plus sign
    EXPECT_TRUE(chitri::pogo_overlap(a, box_at(1, {9.5, 0}, {1, 0}), p));       // end to end, touching
    EXPECT_FALSE(chitri::pogo_overlap(a, box_at(1, {10.5, 0}, {1, 0}), p));
    EXPECT_FALSE(chitri::pogo_overlap(a, box_at(1, {0, 8}, {1, 1}), p));         // diagonal, clear above
    EXPECT_FALSE(chitri::pogo_overlap(a, box_at(2, {0, 0}, {0, 1}), p));        // other face
}

TEST(PogoOverlap, NoTwoHousingsShareTileArea)
{
    for (const int pins : {2, 5}) {
        chitri::params p;
        p.pogoPins = {pins, pins, pins, pins, pins, pins};
        p.pogoMaxAxisAngle = M_PI / 2;  // most candidates, so corners get crowded
        const auto set = chitri::pogo_candidates(chitri::make_tet_net(p.L), p);
        for (std::size_t i = 0; i < set.connectors.size(); ++i)
            for (std::size_t j = i + 1; j < set.connectors.size(); ++j)
                EXPECT_FALSE(chitri::pogo_overlap(set.connectors[i], set.connectors[j], p))
                    << pins << " pins, connectors " << i << " and " << j;
    }
}

}  // namespace

namespace {

// EDAC housings run 18.9 to 26.4 mm; 5 pins need the default 70 mm edges.
TEST(PogoPlacement, EveryJointGetsAConnectorForAnyPinCount)
{
    for (const int pins : {2, 3, 4, 5}) {
        chitri::params p;
        p.pogoPins = {pins, pins, pins, pins, pins, pins};
        const auto set = chitri::pogo_candidates(chitri::make_tet_net(p.L), p);
        for (int s = 0; s < 6; ++s) {
            const bool found = std::any_of(set.connectors.begin(), set.connectors.end(),
                                           [&](const auto& c) { return c.seam == s; });
            EXPECT_TRUE(found) << pins << " pins, joint " << s;
        }
    }
}

}  // namespace

namespace {

// Seams first, then the hinges, each as the two faces and sides that meet there.
TEST(Joints, ThreeSeamsThenThreeHinges)
{
    const auto net = chitri::make_tet_net(60);
    const auto joints = chitri::net_joints(net);
    ASSERT_EQ(joints.size(), 6u);
    for (int k = 0; k < 6; ++k) {
        const auto& j = joints[k];
        const auto& fa = net.faces[j.face_a];
        EXPECT_EQ(fa.sides[j.side_a].partner_face, j.face_b);
        EXPECT_EQ(fa.sides[j.side_a].partner_side, j.side_b);
        EXPECT_EQ(fa.sides[j.side_a].kind, k < 3 ? chitri::side_kind::seam : chitri::side_kind::hinge);
        EXPECT_EQ(j.hinge, k >= 3);
    }
}

// At a hinge the flap swings about that hinge, so pads on the flap meet pins standing on a
// riser on the centre face head-on.
TEST(Pogo, HingeConnectorsCarryPinsOnTheCentreAndPadsOnTheFlap)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    const auto set = chitri::pogo_candidates(net, p);
    int hinge_pairs = 0;
    for (const auto& q : set.pairs) {
        if (q.seam < 3) continue;
        ++hinge_pairs;
        EXPECT_EQ(q.pin_face, 0);
        EXPECT_EQ(net.faces[q.pad_face].role, chitri::face_role::flap);
        EXPECT_LT(q.axis_angle, 1e-6);
        EXPECT_GT(q.riser, 0.0);
        EXPECT_NEAR((q.meet - q.base).norm(), p.pogoStandoff, 1e-9);
    }
    EXPECT_GT(hinge_pairs, 0);
}

int connectors_on(const chitri::pogo_set& set, int joint)
{
    return static_cast<int>(
        std::count_if(set.connectors.begin(), set.connectors.end(), [&](const auto& c) { return c.seam == joint; }));
}

// Every joint gets one housing before any joint gets a second.
TEST(PogoPlacement, EveryJointGetsOneAtDefaults)
{
    const chitri::params p;
    const auto set = chitri::pogo_candidates(chitri::make_tet_net(p.L), p);
    for (int s = 0; s < 6; ++s) {
        EXPECT_GE(connectors_on(set, s), 1) << "joint " << s;
        EXPECT_LE(connectors_on(set, s), p.pogoCandidatesPerJoint) << "joint " << s;
    }
    for (std::size_t i = 0; i < set.connectors.size(); ++i)
        for (std::size_t j = i + 1; j < set.connectors.size(); ++j)
            EXPECT_FALSE(chitri::pogo_overlap(set.connectors[i], set.connectors[j], p));
}

TEST(PogoPlacement, CandidateCountFollowsParam)
{
    chitri::params p;
    p.pogoCandidatesPerJoint = 1;
    const auto set = chitri::pogo_candidates(chitri::make_tet_net(p.L), p);
    for (int s = 0; s < 6; ++s) EXPECT_EQ(connectors_on(set, s), 1) << "joint " << s;
}

TEST(PogoIntervals, EveryJointCloses)
{
    const chitri::params p;
    const auto net = chitri::make_tet_net(p.L);
    for (const auto& j : chitri::net_joints(net)) {
        const auto iv = chitri::closing_intervals(net, j, p);
        ASSERT_FALSE(iv.empty());
        for (const auto& [lo, hi] : iv) {
            EXPECT_GE(lo, p.pogoCornerInset / p.L - 1e-9);
            EXPECT_LE(hi, 1 - p.pogoCornerInset / p.L + 1e-9);
            EXPECT_LT(lo, hi);
        }
    }
}

TEST(PogoIntervals, NoAngleBudgetNoInterval)
{
    chitri::params p;
    p.pogoMaxAxisAngle = -1;
    const auto net = chitri::make_tet_net(p.L);
    for (const auto& j : chitri::net_joints(net)) EXPECT_TRUE(chitri::closing_intervals(net, j, p).empty());
}

// t of a pad along side_a of face_a, from its distance along the pad side
double t_along_side_a(const chitri::net& net, const chitri::joint& j, const chitri::pogo_pair& q,
                      const chitri::params& p)
{
    const bool on_a = q.pad_face == j.face_a;
    const auto& f = net.faces[q.pad_face];
    const int side = on_a ? j.side_a : j.side_b;
    const vec2 a = f.flat[side];
    const vec2 d = f.flat[(side + 1) % f.corners()] - a;
    const double t = (q.pad - a).dot(d) / d.squaredNorm();
    return on_a ? t : 1 - t;
}

TEST(PogoIntervals, EveryPinLiesInAnInterval)
{
    for (const int pins : {2, 5}) {
        chitri::params p;
        p.pogoPins = {pins, pins, pins, pins, pins, pins};
        const auto net = chitri::make_tet_net(p.L);
        const auto joints = chitri::net_joints(net);
        const auto set = chitri::pogo_candidates(net, p);
        for (const auto& c : set.connectors) {
            const auto iv = chitri::closing_intervals(net, joints[c.seam], p);
            const auto within = [&](double t) {
                return std::any_of(iv.begin(), iv.end(), [&](const auto& r) { return t >= r.first - 1e-9 && t <= r.second + 1e-9; });
            };
            const auto& first = set.pairs[c.pairs.front()];
            const auto& last = set.pairs[c.pairs.back()];
            const double t0 = t_along_side_a(net, joints[c.seam], first, p);
            const double t1 = t_along_side_a(net, joints[c.seam], last, p);
            EXPECT_TRUE(within(t0)) << "joint " << c.seam << " t " << t0;
            EXPECT_TRUE(within(t1)) << "joint " << c.seam << " t " << t1;
            // both ends in the same interval
            EXPECT_TRUE(std::any_of(iv.begin(), iv.end(), [&](const auto& r) {
                return std::min(t0, t1) >= r.first - 1e-9 && std::max(t0, t1) <= r.second + 1e-9;
            }));
        }
    }
}

// The MPM back corner nearest the joint just touches the pin tile: 3.95 + 9.8 / tan(70.53 deg) from the seam.
TEST(PogoGeometry, TetrahedronSetsThePadsBackForTheMaleHousing)
{
    const chitri::params p;
    const double a = std::acos(1.0 / 3.0);
    const auto g = chitri::pogo_geometry(a, p);
    EXPECT_EQ(g.standoff, p.pogoStandoff);
    EXPECT_NEAR(g.pad_setback, 3.95 + 9.8 / std::tan(a), 1e-9);
    EXPECT_NEAR(g.riser_angle, M_PI - a, 1e-12);
}

// Across the joint: the whole male housing, back corners included, stays on the inner side of the pin tile.
TEST(PogoGeometry, EveryConvexDihedralKeepsTheMaleHousingInside)
{
    const chitri::params p;
    const double back = p.pogoStandoff + p.pogoMaleHeight;
    for (double deg = 20; deg <= 170; deg += 10) {
        const double a = deg * M_PI / 180;
        const auto g = chitri::pogo_geometry(a, p);
        EXPECT_GE((g.pad_setback - p.pogoHousingWidth / 2) * std::sin(a) - back * std::cos(a), -1e-9) << deg;
        EXPECT_GE(g.pin_setback, p.pogoHousingWidth / 2 - 1e-9) << deg;  // male footprint on its tile
        EXPECT_GE(g.standoff, p.pogoStandoff) << deg;
        if (deg <= 90) EXPECT_EQ(g.standoff, p.pogoStandoff) << deg;
        EXPECT_GE(g.pad_setback, p.pogoPadSetback) << deg;
    }
}

TEST(PogoGeometry, CubeJointSetsThePadsBackByHalfTheHousing)
{
    const chitri::params p;
    const auto g = chitri::pogo_geometry(M_PI / 2, p);
    EXPECT_NEAR(g.pad_setback, p.pogoHousingWidth / 2, 1e-12);
    EXPECT_NEAR(g.standoff, p.pogoStandoff, 1e-12);
    EXPECT_NEAR(g.pin_setback, g.standoff, 1e-12);
}

TEST(PogoGeometry, DihedralOfEveryTetrahedronJoint)
{
    const auto net = chitri::make_tet_net(60);
    for (const auto& j : chitri::net_joints(net))
        EXPECT_NEAR(chitri::dihedral_angle(net, j), std::acos(1.0 / 3.0), 1e-9);
}

chitri::net cube() { return chitri::load_obj_net(std::string{CHITRI_TEST_DATA_DIR} + "/cube.obj"); }

TEST(PogoCube, EveryJointClosesHeadOn)
{
    const chitri::params p;
    const auto net = cube();
    const auto joints = chitri::net_joints(net);
    ASSERT_EQ(joints.size(), 12u);
    for (const auto& j : joints) EXPECT_NEAR(chitri::dihedral_angle(net, j), M_PI / 2, 1e-9);
    const auto set = chitri::pogo_candidates(net, p);
    for (int s = 0; s < 12; ++s) EXPECT_GE(connectors_on(set, s), 1) << "joint " << s;
    const auto g = chitri::pogo_geometry(M_PI / 2, p);
    for (const auto& c : set.connectors) EXPECT_NEAR(c.standoff, g.standoff, 1e-12);
    for (const auto& q : set.pairs) {
        EXPECT_LE(q.axis_angle, p.pogoMaxAxisAngle);
        EXPECT_GT(q.riser, 0.0);
        EXPECT_NEAR((q.meet - q.base).norm(), g.standoff, 1e-9);
        const auto& j = joints[q.seam];
        const int side = q.pad_face == j.face_a ? j.side_a : j.side_b;
        EXPECT_NEAR(dist_to_side(net.faces[q.pad_face], side, q.pad), g.pad_setback, 1e-9);
        EXPECT_TRUE(inside(net.faces[q.pin_face], q.pin));
    }
    for (std::size_t i = 0; i < set.connectors.size(); ++i)
        for (std::size_t j = i + 1; j < set.connectors.size(); ++j)
            EXPECT_FALSE(chitri::pogo_overlap(set.connectors[i], set.connectors[j], p));
}

TEST(PogoCube, JointsPastTheListTakeTheLastPinCount)
{
    chitri::params p;
    p.pogoPins = {2, 2, 2, 2, 2, 3};
    const auto set = chitri::pogo_candidates(cube(), p);
    for (const auto& c : set.connectors) EXPECT_EQ(c.pins, c.seam >= 5 ? 3 : 2) << "joint " << c.seam;
}

}  // namespace
