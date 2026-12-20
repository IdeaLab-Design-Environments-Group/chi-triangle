#include <gtest/gtest.h>

#include <algorithm>
#include <queue>
#include <set>

#include "chitri/board.hpp"
#include "chitri/footprint.hpp"

namespace {

using chitri::edge_kind;
using chitri::node_kind;

class BoardTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { b_ = new chitri::board{chitri::build_board(chitri::params{})}; }
    static void TearDownTestSuite()
    {
        delete b_;
        b_ = nullptr;
    }
    static const chitri::board& b() { return *b_; }

private:
    static chitri::board* b_;
};

chitri::board* BoardTest::b_ = nullptr;

TEST_F(BoardTest, PlacesTwelveLedsAndOneBattery)
{
    int leds = 0;
    int batteries = 0;
    std::vector<int> per_face(4, 0);
    for (const auto& p : b().parts) {
        ASSERT_EQ(p.pads.size(), 2u);
        EXPECT_NE(p.pads[0].net, p.pads[1].net);
        if (p.kind == chitri::part_kind::led) {
            ++leds;
            ++per_face[p.face];
        } else {
            ++batteries;
            EXPECT_EQ(p.face, 0);
        }
    }
    EXPECT_EQ(leds, 12);
    EXPECT_EQ(batteries, 1);
    for (int n : per_face) EXPECT_EQ(n, 3);
}

// Part sizes come from the fab footprints, rotated with the part.
TEST_F(BoardTest, PartsTakeTheirPadsFromFootprints)
{
    const auto lib = chitri::load_parts_library(chitri::default_footprint_dir());
    for (const auto& p : b().parts) {
        const auto& fp = p.kind == chitri::part_kind::led ? lib.led : lib.battery;
        EXPECT_EQ(p.footprint, fp.name);
        EXPECT_NEAR(p.body.x(), fp.courtyard.x(), 1e-9);
        EXPECT_NEAR(p.body.y(), fp.courtyard.y(), 1e-9);
        EXPECT_NEAR(p.axis.norm(), 1, 1e-9);
        const auto& pwr = p.pads[0].net == chitri::pwr_net ? p.pads[0] : p.pads[1];
        const auto& gnd = p.pads[0].net == chitri::pwr_net ? p.pads[1] : p.pads[0];
        if (p.kind == chitri::part_kind::led) {
            EXPECT_NEAR((pwr.pos - gnd.pos).norm(), 3.4, 1e-9);
            EXPECT_NEAR(pwr.size.x(), 1.4, 1e-9);
        } else {
            // + on a holder tab, - on the pad under the cell
            EXPECT_NEAR((pwr.pos - p.pos).norm(), 11.45, 1e-9);
            EXPECT_NEAR((gnd.pos - p.pos).norm(), 0, 1e-9);
            EXPECT_TRUE(gnd.round);
        }
    }
}

// Distance from p to segment a-b.
double to_segment(const chitri::vec2& p, const chitri::vec2& a, const chitri::vec2& b)
{
    const chitri::vec2 d = b - a;
    const double t = std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
    return (p - (a + t * d)).norm();
}

// Cables on top go round parts with a cable radius to spare: never into the holder or the
// coin cell, never across an LED package between its pads.
TEST_F(BoardTest, NoCableRunsOverAPart)
{
    const auto& g = b().graph;
    const double r = b().params.cableDiameter / 2;
    int checked = 0;
    for (const auto& e : g.edges) {
        if ((e.kind != chitri::edge_kind::run && e.kind != chitri::edge_kind::pad) || e.side != chitri::layer_side::top)
            continue;
        const auto& a = g.nodes[e.a];
        const auto& c = g.nodes[e.b];
        for (const auto& pt : b().parts) {
            if (pt.face != a.face) continue;
            ++checked;
            const chitri::vec2 across(-pt.axis.y(), pt.axis.x());
            const bool battery = pt.kind == chitri::part_kind::battery;
            if (battery) EXPECT_GT(to_segment(pt.pos, a.pos, c.pos), 10.0 + r - 1e-9);
            // holder body from the + tab's inner edge to the far end; LED package between its pads
            const double lo = battery ? -10.2 - r : -1.0;
            const double hi = battery ? pt.body.x() / 2 + r : 1.0;
            const double half = battery ? pt.body.y() / 2 + r : 0.85 + r;
            for (int k = 0; k <= 200; ++k) {
                const chitri::vec2 q = a.pos + (c.pos - a.pos) * (k / 200.0) - pt.pos;
                const double x = q.dot(pt.axis);
                EXPECT_FALSE(x > lo + 1e-9 && x < hi - 1e-9 && std::abs(q.dot(across)) < half - 1e-9) << pt.id;
            }
        }
    }
    EXPECT_GT(checked, 0);
}

// The - pad lies under the cell, so its cable comes up through the tile from underneath.
TEST_F(BoardTest, PadsUnderTheCellAreReachedFromUnderneath)
{
    for (const auto& pt : b().parts) {
        if (pt.kind != chitri::part_kind::battery) continue;
        for (std::size_t i = 0; i < pt.pads.size(); ++i) {
            const auto& n = b().graph.nodes[pt.pad_nodes[i]];
            const bool under = (pt.pads[i].pos - pt.pos).norm() < 10.0;
            EXPECT_EQ(n.side, under ? chitri::layer_side::bottom : chitri::layer_side::top) << pt.pads[i].net;
        }
    }
}

TEST_F(BoardTest, NoHoleUnderAPart)
{
    const chitri::params p;
    for (const auto& pt : b().parts) {
        const chitri::vec2 across(-pt.axis.y(), pt.axis.x());
        for (const auto& h : b().holes) {
            if (h.face != pt.face) continue;
            const chitri::vec2 d = h.pos - pt.pos;
            const bool inside = std::abs(d.dot(pt.axis)) < pt.body.x() / 2 + p.hole_diameter() / 2 &&
                                std::abs(d.dot(across)) < pt.body.y() / 2 + p.hole_diameter() / 2;
            EXPECT_FALSE(inside) << pt.id;
        }
    }
}

TEST(Board, PogoPitchComesFromThePinHeader)
{
    chitri::params p;
    p.pogoPitch = 1.0;
    EXPECT_NEAR(chitri::build_board(p).params.pogoPitch, 2.54, 1e-12);
}

// Cuts are threaded after folding, so a cut is the straight distance across the folded shape.
TEST_F(BoardTest, InsideCutsJoinHoleUndersidesOnDifferentFaces)
{
    const chitri::params p;
    const auto& g = b().graph;
    int cuts = 0;
    for (const auto& e : g.edges) {
        if (e.kind != chitri::edge_kind::inside) continue;
        ++cuts;
        const auto& a = g.nodes[e.a];
        const auto& c = g.nodes[e.b];
        ASSERT_EQ(a.kind, chitri::node_kind::hole);
        ASSERT_EQ(c.kind, chitri::node_kind::hole);
        EXPECT_EQ(a.side, chitri::layer_side::bottom);
        EXPECT_EQ(c.side, chitri::layer_side::bottom);
        EXPECT_NE(a.face, c.face);
        EXPECT_LE(e.length, p.maxRun + 1e-9);
        const auto& fa = b().net.faces[a.face];
        const auto& fc = b().net.faces[c.face];
        EXPECT_NEAR(e.length, (fa.to_folded(a.pos) - fc.to_folded(c.pos)).norm(), 1e-9);
        EXPECT_LT(e.length, (a.pos - c.pos).norm() + 1e-9);  // never longer than flat
    }
    EXPECT_GT(cuts, 0);
}

TEST_F(BoardTest, TerminalsCoverEveryPadBatteryFirst)
{
    ASSERT_EQ(b().terminals.size(), 2u);
    EXPECT_EQ(b().terminals[0].net, "PWR");
    EXPECT_EQ(b().terminals[1].net, "GND");
    for (const auto& t : b().terminals) {
        EXPECT_EQ(t.nodes.size(), 13u);
        EXPECT_EQ(b().graph.nodes[t.nodes.front()].kind, node_kind::battery_pad);
    }
}

TEST_F(BoardTest, HoleSidesShareResourceAndThrough)
{
    const auto& g = b().graph;
    std::set<std::pair<int, int>> throughs;
    for (const auto& e : g.edges)
        if (e.kind == edge_kind::through) throughs.insert({std::min(e.a, e.b), std::max(e.a, e.b)});
    for (const auto& h : b().holes) {
        EXPECT_EQ(g.nodes[h.top_node].resource, g.nodes[h.bottom_node].resource);
        EXPECT_EQ(g.nodes[h.top_node].side, chitri::layer_side::top);
        EXPECT_EQ(g.nodes[h.bottom_node].side, chitri::layer_side::bottom);
        EXPECT_TRUE(throughs.count({std::min(h.top_node, h.bottom_node), std::max(h.top_node, h.bottom_node)}));
    }
}

TEST_F(BoardTest, RunsStayOnOneFaceAndSide)
{
    const auto& g = b().graph;
    const chitri::params p;
    for (const auto& e : g.edges) {
        if (e.kind != edge_kind::run) continue;
        EXPECT_EQ(g.nodes[e.a].face, g.nodes[e.b].face);
        EXPECT_NE(e.side, chitri::layer_side::none);
        // pogo pins and pads sit on the inner side, so cables reach them from underneath
        for (const int v : {e.a, e.b})
            if (g.nodes[v].kind == node_kind::pogo_end) EXPECT_EQ(e.side, chitri::layer_side::bottom);
            else EXPECT_EQ(g.nodes[v].side, e.side);
        EXPECT_LE(e.length, p.maxRun + 1e-9);
        EXPECT_GE(e.field_angle, 0);
        EXPECT_LE(e.field_angle, M_PI / 4 + 1e-9);
    }
}

// A cable runs straight between any two anchors on a face, so pads link to each other directly
// and runs reach across the face instead of hopping hole to hole.
TEST_F(BoardTest, RunsJoinAnchorsStraightAcrossTheFace)
{
    const auto& g = b().graph;
    double longest = 0;
    int pad_to_pad = 0;
    for (const auto& e : g.edges) {
        if (e.kind != edge_kind::run && e.kind != edge_kind::pad) continue;
        longest = std::max(longest, e.length);
        const auto pad = [&](int v) {
            return g.nodes[v].kind == node_kind::led_pad || g.nodes[v].kind == node_kind::battery_pad;
        };
        if (pad(e.a) && pad(e.b)) {
            ++pad_to_pad;
            EXPECT_EQ(e.kind, edge_kind::pad);
            EXPECT_EQ(e.side, chitri::layer_side::top);
        }
    }
    EXPECT_GT(longest, 0.5 * chitri::params{}.L);
    EXPECT_GT(pad_to_pad, 0);
}

TEST_F(BoardTest, EveryHingeHasSpacedSlots)
{
    const chitri::params p;
    for (int flap = 1; flap < 4; ++flap) {
        std::vector<chitri::vec2> pos;
        for (const auto& s : b().slots)
            if (s.flap == flap) pos.push_back(s.pos);
        ASSERT_GE(pos.size(), 3u) << "flap " << flap;
        for (std::size_t i = 0; i < pos.size(); ++i)
            for (std::size_t j = i + 1; j < pos.size(); ++j)
                EXPECT_GE((pos[i] - pos[j]).norm(), 0.8 * p.wire_pitch() - 1e-9);
    }
    const auto& g = b().graph;
    for (const auto& s : b().slots) {
        const int r = g.nodes[s.centre_top].resource;
        for (const int v : {s.centre_top, s.flap_top, s.centre_bottom, s.flap_bottom})
            EXPECT_EQ(g.nodes[v].resource, r);
        EXPECT_EQ(g.nodes[s.centre_top].face, 0);
        EXPECT_EQ(g.nodes[s.centre_bottom].face, 0);
        EXPECT_EQ(g.nodes[s.flap_top].face, s.flap);
        EXPECT_EQ(g.nodes[s.flap_bottom].face, s.flap);
        EXPECT_EQ(g.nodes[s.centre_top].side, chitri::layer_side::top);
        EXPECT_EQ(g.nodes[s.flap_bottom].side, chitri::layer_side::bottom);
    }
    int top = 0;
    int bottom = 0;
    for (const auto& e : g.edges)
        if (e.kind == edge_kind::hinge) {
            EXPECT_EQ(g.nodes[e.a].side, e.side);
            EXPECT_EQ(g.nodes[e.b].side, e.side);
            (e.side == chitri::layer_side::top ? top : bottom) += 1;
        }
    EXPECT_EQ(top, static_cast<int>(b().slots.size()));
    EXPECT_EQ(bottom, static_cast<int>(b().slots.size()));
}

TEST_F(BoardTest, PogoEdgesJoinPinAndPad)
{
    const auto& g = b().graph;
    int pogo_edges = 0;
    for (const auto& e : g.edges)
        if (e.kind == edge_kind::pogo) {
            ++pogo_edges;
            EXPECT_EQ(g.nodes[e.a].resource, g.nodes[e.b].resource);
            EXPECT_NEAR((g.nodes[e.a].folded - g.nodes[e.b].folded).norm(), 0, 1e-9);
        }
    EXPECT_EQ(pogo_edges, static_cast<int>(b().pogos.size()));
    EXPECT_GT(pogo_edges, 0);
}

TEST_F(BoardTest, NoHoleUnderAConnectorHousing)
{
    const chitri::params p;
    ASSERT_FALSE(b().connectors.empty());
    for (const auto& h : b().holes)
        for (const auto& c : b().connectors)
            EXPECT_FALSE(chitri::pogo_covers(c, h.face, h.pos, p.hole_diameter() / 2, p));
}

TEST_F(BoardTest, EveryTerminalReachableIgnoringCapacity)
{
    const auto& g = b().graph;
    std::vector<std::vector<int>> adj(g.nodes.size());
    for (const auto& e : g.edges) {
        adj[e.a].push_back(e.b);
        adj[e.b].push_back(e.a);
    }
    for (const auto& t : b().terminals) {
        std::vector<char> seen(g.nodes.size(), 0);
        std::queue<int> q;
        q.push(t.nodes.front());
        seen[t.nodes.front()] = 1;
        while (!q.empty()) {
            const int v = q.front();
            q.pop();
            for (int w : adj[v])
                if (!seen[w]) {
                    seen[w] = 1;
                    q.push(w);
                }
        }
        for (int v : t.nodes) EXPECT_TRUE(seen[v]) << t.net << " node " << v;
    }
}

TEST_F(BoardTest, ResourcesInRangeAndFoldedMatchesFace)
{
    const auto& g = b().graph;
    for (const auto& n : g.nodes) {
        EXPECT_GE(n.resource, 0);
        EXPECT_LT(n.resource, g.resource_count);
        if (n.kind == node_kind::pogo_end) continue;
        EXPECT_NEAR((b().net.faces[n.face].to_folded(n.pos) - n.folded).norm(), 0, 1e-9);
    }
}

}  // namespace
