#include <gtest/gtest.h>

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

// A pin's tail passes through the tile, so its cable is soldered on the outer side.
TEST_F(BoardTest, PogoTailsAreSolderedOnTop)
{
    for (std::size_t q = 0; q < b().pogos.size(); ++q)
        for (const int v : {b().pogo_pin_nodes[q], b().pogo_pad_nodes[q]})
            EXPECT_EQ(b().graph.nodes[v].side, chitri::layer_side::top) << "pair " << q;
}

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

// Each LED points at its corner with PWR inward, so PWR rings the inside of a face and GND the
// outside, and the two nets never have to cross.
TEST_F(BoardTest, EveryLedPointsAtItsCornerWithPwrInward)
{
    for (const auto& pt : b().parts) {
        if (pt.kind != chitri::part_kind::led) continue;
        const auto& f = b().net.faces[pt.face];
        const chitri::vec2 centre = (f.flat[0] + f.flat[1] + f.flat[2]) / 3;
        EXPECT_NEAR(std::abs(pt.axis.dot((pt.pos - centre).normalized())), 1.0, 1e-9) << pt.id;
        const auto& pwr = pt.pads[0].net == "PWR" ? pt.pads[0] : pt.pads[1];
        const auto& gnd = pt.pads[0].net == "PWR" ? pt.pads[1] : pt.pads[0];
        EXPECT_LT((pwr.pos - centre).norm(), (gnd.pos - centre).norm()) << pt.id;
    }
}

TEST_F(BoardTest, BatteryPointsAtCornerZeroSquareToItsHinge)
{
    const auto& f = b().net.faces[0];
    ASSERT_EQ(f.sides[1].kind, chitri::side_kind::hinge);
    const chitri::vec2 hinge = (f.flat[2] - f.flat[1]).normalized();
    for (const auto& pt : b().parts) {
        if (pt.kind != chitri::part_kind::battery) continue;
        EXPECT_NEAR(pt.axis.dot(hinge), 0, 1e-9);
        EXPECT_GT(pt.axis.dot(f.flat[0] - pt.pos), 0);
    }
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

TEST(Board, PogoPitchComesFromThePinHeader)
{
    chitri::params p;
    p.pogoPitch = 1.0;
    EXPECT_NEAR(chitri::build_board(p).params.pogoPitch, 2.54, 1e-12);
}

// Pogo connectors are the only links between faces.
TEST_F(BoardTest, FacesMeetOnlyThroughPogoPins)
{
    const auto& g = b().graph;
    for (const auto& e : g.edges) {
        if (e.kind != chitri::edge_kind::pogo) EXPECT_EQ(g.nodes[e.a].face, g.nodes[e.b].face);
    }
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
