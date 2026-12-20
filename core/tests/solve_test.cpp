#include <gtest/gtest.h>

#include <vector>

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

// Faces connect only through pogo connectors: no cable wraps a hinge or cuts across the inside.
void expect_pogo_only(const chitri::solution& s)
{
    EXPECT_GT(total(s, chitri::edge_kind::pogo), 0);
    EXPECT_EQ(total(s, chitri::edge_kind::hinge), 0);
    EXPECT_EQ(total(s, chitri::edge_kind::inside), 0);
}

// One solve at the defaults, shared: solving is the slow part of the suite.
const chitri::solution& default_solution()
{
    static const chitri::solution s = chitri::solve(chitri::params{});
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

TEST(Solve, FivePinConnectorsVerify)
{
    chitri::params p;
    p.pogoPins = {5, 5, 5, 5, 5, 5};
    const auto s = chitri::solve(p);
    expect_verified(s);
    expect_pogo_only(s);
    EXPECT_LE(chitri::connectors_used(s).size(), 3u);
}

TEST(Solve, VerifierCatchesBridgeBetweenNets)
{
    auto s = default_solution();
    const auto& g = s.b.graph;
    std::vector<int> owner(g.nodes.size(), -1);
    for (int n = 0; n < 2; ++n)
        for (const int e : s.routes.nets[n].edges) owner[g.edges[e].a] = owner[g.edges[e].b] = n;
    // any graph edge from a PWR node to a GND node, added to PWR, joins the two trees
    int bridge = -1;
    for (int e = 0; e < static_cast<int>(g.edges.size()) && bridge < 0; ++e)
        if (owner[g.edges[e].a] >= 0 && owner[g.edges[e].b] >= 0 && owner[g.edges[e].a] != owner[g.edges[e].b])
            bridge = e;
    ASSERT_GE(bridge, 0);
    s.routes.nets[0].edges.push_back(bridge);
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
