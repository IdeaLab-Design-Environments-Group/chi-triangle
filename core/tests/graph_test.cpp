#include <gtest/gtest.h>

#include "chitri/graph.hpp"

namespace {

// Holes and pogo pins both lock a cable, each by its own crossing edge.
TEST(ThroughEdges, PogoEndsAreLockedByTheirPogoEdge)
{
    chitri::routing_graph g;
    g.nodes.resize(4);
    g.nodes[2].kind = g.nodes[3].kind = chitri::node_kind::pogo_end;
    g.edges.push_back(chitri::edge{0, 1, chitri::edge_kind::through, chitri::layer_side::none, 0});
    g.edges.push_back(chitri::edge{2, 3, chitri::edge_kind::pogo, chitri::layer_side::none, 0});
    g.edges.push_back(chitri::edge{1, 2, chitri::edge_kind::run, chitri::layer_side::bottom, 3});
    EXPECT_EQ(chitri::through_edges(g), (std::vector<int>{0, 0, 1, 1}));
}

// A pad reached from underneath, through the tile, has room for one cable only.
TEST(CableLimit, PadReachedFromUnderneathTakesOneCable)
{
    const chitri::params p;
    chitri::node n;
    n.kind = chitri::node_kind::battery_pad;
    n.side = chitri::layer_side::top;
    EXPECT_EQ(chitri::cable_limit(n, p), p.batteryPadCables);
    n.side = chitri::layer_side::bottom;
    EXPECT_EQ(chitri::cable_limit(n, p), 1);
    n.kind = chitri::node_kind::led_pad;
    n.side = chitri::layer_side::top;
    EXPECT_EQ(chitri::cable_limit(n, p), p.ledPadCables);
    n.kind = chitri::node_kind::hole;
    EXPECT_EQ(chitri::cable_limit(n, p), -1);
}

}  // namespace
