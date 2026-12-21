#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "chitri/cables.hpp"
#include "chitri/freespace.hpp"

namespace {

using chitri::layer_side;

const chitri::board& default_board()
{
    static const chitri::board b = chitri::build_board(chitri::params{});
    return b;
}

// The pads of one net on one face, as cable ends.
std::vector<chitri::solder_point> net_points(const chitri::board& b, int net, int face)
{
    std::vector<chitri::solder_point> out;
    for (const int v : b.terminals[net].nodes)
        if (b.graph.nodes[v].face == face) out.push_back({v, b.graph.nodes[v].pos, b.graph.nodes[v].side});
    return out;
}

TEST(CableFreeSpace, PartBodiesBlockTheTopOnly)
{
    const auto& b = default_board();
    for (const chitri::part& pt : b.parts) {
        const chitri::face_sides fs = chitri::face_free_space(b, pt.face);
        EXPECT_FALSE(chitri::contains(fs.top, pt.pos)) << pt.id;
        EXPECT_TRUE(chitri::contains(fs.bottom, pt.pos)) << pt.id;
    }
}

// Pogo tails stand up through the tile: a top cable never passes over one.
TEST(CableCandidates, KeepTopPiecesOffPogoTails)
{
    const auto& b = default_board();
    const chitri::params& p = b.params;
    std::vector<std::pair<int, chitri::vec2>> tails;
    for (std::size_t q = 0; q < b.pogos.size(); ++q)
        for (const int v : {b.pogo_pin_nodes[q], b.pogo_pad_nodes[q]})
            tails.push_back({b.graph.nodes[v].face, b.graph.nodes[v].pos});
    for (int net = 0; net < static_cast<int>(b.terminals.size()); ++net)
        for (int face = 0; face < static_cast<int>(b.net.faces.size()); ++face) {
            const chitri::face_sides fs = chitri::face_free_space(b, face);
            const auto points = net_points(b, net, face);
            const auto g = chitri::build_cable_graph(fs, chitri::hole_slots(fs, points, p), points, p);
            for (int i = 0; i < static_cast<int>(points.size()); ++i)
                for (int j = i + 1; j < static_cast<int>(points.size()); ++j)
                    for (const auto& c : chitri::cable_candidates(g, face, i, j, p))
                        for (const auto& s : c.segments) {
                            if (s.side != layer_side::top) continue;
                            for (const auto& [f, t] : tails) {
                                if (f != face) continue;
                                const chitri::vec2 d = s.b - s.a;
                                const double u = std::clamp((t - s.a).dot(d) / d.squaredNorm(), 0.0, 1.0);
                                EXPECT_GE((t - (s.a + u * d)).norm(), p.cableDiameter / 2)
                                    << "net " << net << " face " << face;
                            }
                        }
        }
}

TEST(CableFreeSpace, HousingClearUndersideAvoidsEveryHousing)
{
    const auto& b = default_board();
    for (std::size_t i = 0; i < b.connectors.size(); ++i) {
        const chitri::pogo_connector& c = b.connectors[i];
        const chitri::face_sides fs = chitri::face_free_space(b, c.pad_face);
        const chitri::face_sides clear = chitri::clear_of_housings(b, fs);
        EXPECT_TRUE(chitri::contains(fs.bottom, c.female_centre)) << i;
        EXPECT_FALSE(chitri::contains(clear.bottom, c.female_centre)) << i;
    }
}

TEST(CableCandidates, StayInFreeSpaceAndChangeSideAtEachHole)
{
    const auto& b = default_board();
    const chitri::params& p = b.params;
    for (int face = 0; face < static_cast<int>(b.net.faces.size()); ++face) {
        const chitri::face_sides fs = chitri::face_free_space(b, face);
        const auto points = net_points(b, 0, face);
        ASSERT_GE(points.size(), 2u);
        const auto g = chitri::build_cable_graph(fs, chitri::hole_slots(fs, points, p), points, p);
        const auto cands = chitri::cable_candidates(g, face, 0, 1, p);
        ASSERT_FALSE(cands.empty()) << "face " << face;
        for (const auto& c : cands) {
            ASSERT_EQ(c.segments.size(), c.holes.size() + 1);
            EXPECT_LE(static_cast<int>(c.holes.size()), p.maxCableHoles);
            EXPECT_EQ(c.segments.front().side, points[0].side);
            EXPECT_EQ(c.segments.back().side, points[1].side);
            double length = 0;
            for (std::size_t i = 0; i < c.segments.size(); ++i) {
                const auto& s = c.segments[i];
                const auto& space = s.side == layer_side::top ? fs.top : fs.bottom;
                EXPECT_TRUE(chitri::segment_inside(space, s.a, s.b)) << "face " << face << " segment " << i;
                if (i > 0) {
                    EXPECT_NE(s.side, c.segments[i - 1].side);
                    EXPECT_LT((s.a - c.segments[i - 1].b).norm(), 1e-9);
                }
                length += (s.b - s.a).norm();
            }
            EXPECT_NEAR(length, c.length, 1e-6);
        }
    }
}

TEST(CableCandidates, CheapestComesFirst)
{
    const auto& b = default_board();
    const chitri::params& p = b.params;
    const chitri::face_sides fs = chitri::face_free_space(b, 1);
    const auto points = net_points(b, 1, 1);
    const auto g = chitri::build_cable_graph(fs, chitri::hole_slots(fs, points, p), points, p);
    const auto cands = chitri::cable_candidates(g, 1, 0, 1, p);
    const auto cost = [&](const chitri::cable_candidate& c) {
        return p.wLen * c.length + p.wHole * static_cast<double>(c.holes.size());
    };
    for (std::size_t i = 1; i < cands.size(); ++i) EXPECT_LE(cost(cands[i - 1]), cost(cands[i]) + 1e-9);
}

// A leg or pad is soldered, so no hole may be drilled through it.
TEST(CableFreeSpace, HoleSlotsStayOffPads)
{
    const auto& b = default_board();
    const chitri::params& p = b.params;
    for (const auto& f : b.net.faces) {
        const chitri::face_sides fs = chitri::face_free_space(b, f.id);
        std::vector<chitri::solder_point> points = net_points(b, 0, f.id);
        const auto gnd = net_points(b, 1, f.id);
        points.insert(points.end(), gnd.begin(), gnd.end());
        for (const chitri::vec2& q : chitri::hole_slots(fs, points, p))
            EXPECT_TRUE(chitri::clear_of_pads(b, f.id, q, p.hole_diameter() / 2 + p.holeWeb))
                << "face " << f.id << " slot " << q.transpose();
    }
}

TEST(CableFreeSpace, PointOnAPadIsNotClear)
{
    const auto& b = default_board();
    for (const chitri::part& pt : b.parts)
        for (const chitri::part_pad& pad : pt.pads) {
            EXPECT_FALSE(chitri::clear_of_pads(b, pt.face, pad.pos, 0.0)) << pt.id;
            const double reach = pad.size.x() / 2;
            EXPECT_FALSE(chitri::clear_of_pads(b, pt.face, pad.pos + pt.axis * (reach + 0.4), 0.5)) << pt.id;
        }
}

}  // namespace
