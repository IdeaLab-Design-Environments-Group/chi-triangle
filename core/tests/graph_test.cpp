#include <gtest/gtest.h>

#include <cmath>

#include "chitri/graph.hpp"

namespace {

using chitri::edge;
using chitri::edge_kind;

TEST(EdgeCost, AlignedRunCostsItsLength)
{
    const chitri::params p;
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::run, {}, 3.0, 0.0}, p), 3.0, 1e-12);
    // a cross field repeats every 90 deg, so a perpendicular run is aligned too
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::run, {}, 3.0, M_PI / 2}, p), 3.0, 1e-9);
}

TEST(EdgeCost, DiagonalRunPaysFullFieldPenalty)
{
    chitri::params p;
    p.wField = 2;
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::run, {}, 3.0, M_PI / 4}, p), 9.0, 1e-9);
}

// A cut across the inside is off every face, so the field does not price it.
TEST(EdgeCost, InsideCutCostsItsLengthPlusWInside)
{
    chitri::params p;
    p.wField = 2;
    p.wInside = 20;
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::inside, {}, 7.0, M_PI / 4}, p), 27.0, 1e-12);
}

TEST(EdgeCost, HingeAndPogoAddFixedCost)
{
    chitri::params p;
    p.wHinge = 5;
    p.wPogo = 20;
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::hinge, {}, 0, 0}, p), 5, 1e-12);
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::pogo, {}, 0, 0}, p), 20, 1e-12);
    p.wThrough = 0.5;
    EXPECT_NEAR(chitri::edge_cost(edge{0, 1, edge_kind::through, {}, 0, 0}, p), 0.5, 1e-12);
}

// Holes and pogo pins both lock a cable, each by its own crossing edge.
TEST(ThroughEdges, PogoEndsAreLockedByTheirPogoEdge)
{
    chitri::routing_graph g;
    g.nodes.resize(4);
    g.nodes[2].kind = g.nodes[3].kind = chitri::node_kind::pogo_end;
    g.edges.push_back(chitri::edge{0, 1, chitri::edge_kind::through, chitri::layer_side::none, 0, 0});
    g.edges.push_back(chitri::edge{2, 3, chitri::edge_kind::pogo, chitri::layer_side::none, 0, 0});
    g.edges.push_back(chitri::edge{1, 2, chitri::edge_kind::run, chitri::layer_side::bottom, 3, 0});
    EXPECT_EQ(chitri::through_edges(g), (std::vector<int>{0, 0, 1, 1}));
}

}  // namespace
