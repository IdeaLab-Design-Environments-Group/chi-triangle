#include <gtest/gtest.h>

#include <set>
#include <vector>

#include "chitri/select.hpp"
#include "chitri/solve.hpp"

namespace {

int total(const chitri::solution& s, chitri::edge_kind kind)
{
    return chitri::count_edges(s, 0, kind) + chitri::count_edges(s, 1, kind);
}

void expect_verified(const chitri::solution& s)
{
    EXPECT_TRUE(s.routes.converged);
    EXPECT_TRUE(s.check.ok);
    EXPECT_TRUE(s.check.shorts.empty());
    ASSERT_EQ(s.check.nets.size(), 2u);
    int pads = 0;
    for (const auto& n : s.check.nets) {
        EXPECT_TRUE(n.connected) << n.net;
        EXPECT_EQ(n.reached, 13) << n.net;
        pads += n.terminals;
    }
    EXPECT_EQ(pads, 26);  // 24 LED pads plus 2 battery pads
}

// Faces connect only through pogo connectors: every other used edge stays on one face.
void expect_pogo_only(const chitri::solution& s)
{
    EXPECT_GT(total(s, chitri::edge_kind::pogo), 0);
    const auto& g = s.b.graph;
    for (const auto& r : s.routes.nets)
        for (const int i : r.edges)
            if (g.edges[i].kind != chitri::edge_kind::pogo)
                EXPECT_EQ(g.nodes[g.edges[i].a].face, g.nodes[g.edges[i].b].face) << r.net << " edge " << i;
}

// One solve at the defaults, shared: solving is the slow part of the suite.
const chitri::solution& default_solution()
{
    static const chitri::solution s = chitri::solve(chitri::params{});
    return s;
}

const chitri::solution& five_pin_solution()
{
    static const chitri::solution s = [] {
        chitri::params p;
        p.pogoPins = {5, 5, 5, 5, 5, 5};
        return chitri::solve(p);
    }();
    return s;
}

// Three joints link four faces, and one housing per joint can carry both nets.
TEST(Solve, DefaultParamsVerify)
{
    const auto& s = default_solution();
    expect_verified(s);
    expect_pogo_only(s);
    EXPECT_LE(chitri::connectors_used(s).size(), 3u);
}

TEST(Solve, OneHousingPerJoint)
{
    for (const auto* s : {&default_solution(), &five_pin_solution()}) {
        std::set<int> joints;
        for (const int c : chitri::connectors_used(*s))
            EXPECT_TRUE(joints.insert(s->b.connectors[c].seam).second) << "joint " << s->b.connectors[c].seam;
    }
}

// Cables end at a pin's tail: no hole under a housing in use, no cable over a pin it does not end at.
TEST(Solve, NoCableThreadsThroughAPogoHousing)
{
    const auto& s = default_solution();
    EXPECT_EQ(chitri::pogo_threading_errors(s.b, s.routes.nets), std::vector<std::string>{});
}

TEST(Solve, NoHoleThroughAPad)
{
    const auto& s = default_solution();
    EXPECT_EQ(chitri::pad_hole_errors(s.b, s.routes.nets), std::vector<std::string>{});
}

TEST(Solve, FivePinConnectorsVerify)
{
    const auto& s = five_pin_solution();
    expect_verified(s);
    expect_pogo_only(s);
}

TEST(Solve, VerifierCatchesBridgeBetweenNets)
{
    auto s = default_solution();
    auto& g = s.b.graph;
    // a wire from a PWR pad to a GND pad, added to PWR, joins the two trees
    const int pwr = s.b.terminals[0].nodes.front();
    const int gnd = s.b.terminals[1].nodes.front();
    s.routes.nets[0].edges.push_back(static_cast<int>(g.edges.size()));
    g.edges.push_back({pwr, gnd, chitri::edge_kind::run, chitri::layer_side::top, 1.0});
    const auto v = chitri::verify(g, s.b.terminals, s.routes.nets, chitri::pogo_close_tol);
    EXPECT_FALSE(v.ok);
    EXPECT_FALSE(v.shorts.empty());
}

TEST(Solve, VerifierCatchesCutWire)
{
    auto s = default_solution();
    auto& pwr = s.routes.nets[0].edges;
    ASSERT_FALSE(pwr.empty());
    pwr.erase(pwr.begin());  // a tree edge: removing it cuts a terminal off
    const auto v = chitri::verify(s.b.graph, s.b.terminals, s.routes.nets, chitri::pogo_close_tol);
    EXPECT_FALSE(v.ok);
    EXPECT_LT(v.nets[0].reached, v.nets[0].terminals);
}

}  // namespace
