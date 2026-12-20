#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <vector>

#include "chitri/router.hpp"
#include "fixtures.hpp"

namespace {

namespace fx = chitri::fixtures;

std::vector<int> sorted(std::vector<int> v)
{
    std::sort(v.begin(), v.end());
    return v;
}

std::set<int> nodes_of(const chitri::routing_graph& g, const chitri::net_route& r)
{
    std::set<int> out;
    for (const int e : r.edges) {
        out.insert(g.edges[e].a);
        out.insert(g.edges[e].b);
    }
    return out;
}

std::set<int> resources_of(const chitri::routing_graph& g, const chitri::net_route& r)
{
    std::set<int> out;
    for (const int n : nodes_of(g, r)) out.insert(g.nodes[n].resource);
    return out;
}

TEST(RouteNets, OneNetTakesCheapestPath)
{
    fx::diamond_ids id{};
    const auto pr = fx::diamond(id);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 1u);
    EXPECT_EQ(res.nets[0].net, "SIG");
    EXPECT_EQ(sorted(res.nets[0].edges), sorted({id.sa, id.at}));
    EXPECT_TRUE(res.converged);
    EXPECT_EQ(res.iterations, 1);
}

TEST(RouteNets, CongestionPushesOneNetOntoDetour)
{
    fx::crossing_ids id{};
    const auto pr = fx::crossing(id);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 2u);
    EXPECT_TRUE(res.converged);
    EXPECT_GT(res.iterations, 1);  // both start on m, so at least one rip-up is needed
    EXPECT_EQ(sorted(res.nets[0].edges), sorted({id.a1m, id.mb1}));
    EXPECT_EQ(sorted(res.nets[1].edges), sorted({id.a2d, id.db2}));

    const auto r0 = resources_of(pr.g, res.nets[0]);
    for (const int r : resources_of(pr.g, res.nets[1])) EXPECT_EQ(r0.count(r), 0u);
}

int degree(const chitri::routing_graph& g, const std::vector<int>& edges, int v)
{
    int d = 0;
    for (const int e : edges) d += (g.edges[e].a == v) + (g.edges[e].b == v);
    return d;
}

// A cable splits only where it is soldered, so the star's centre is passed through, never branched at.
TEST(RouteNets, CableBranchesOnlyAtTerminals)
{
    fx::star_ids id{};
    auto pr = fx::star(id);
    fx::add_edge(pr.g, id.t1, id.t2, chitri::edge_kind::run, 6);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 1u);
    const auto& edges = res.nets[0].edges;
    const auto touched = nodes_of(pr.g, res.nets[0]);
    for (const int t : {id.t0, id.t1, id.t2}) EXPECT_EQ(touched.count(t), 1u);
    EXPECT_EQ(touched.count(id.x), 0u);
    EXPECT_LE(degree(pr.g, edges, id.c), 2);
    EXPECT_EQ(edges.size() + 1, touched.size());  // connected with n-1 edges is a tree
}

// Four LED pads around a hub pad t0; two cables fit on one pad, so the third goes on round.
TEST(RouteNets, PadTakesAtMostItsCableLimit)
{
    fx::problem pr;
    auto& g = pr.g;
    std::vector<int> t;
    for (int i = 0; i < 4; ++i) {
        t.push_back(fx::add_node(g));
        g.nodes.back().kind = chitri::node_kind::led_pad;
    }
    for (int i = 1; i < 4; ++i) fx::add_edge(g, t[0], t[i], chitri::edge_kind::run, 1);
    fx::add_edge(g, t[1], t[2], chitri::edge_kind::run, 5);
    fx::add_edge(g, t[2], t[3], chitri::edge_kind::run, 5);
    pr.terminals = {{"SIG", t}};
    chitri::params p;
    p.ledPadCables = 2;
    const auto res = chitri::route_nets(g, pr.terminals, p);
    const auto touched = nodes_of(g, res.nets[0]);
    for (const int v : t) EXPECT_EQ(touched.count(v), 1u);
    for (const int v : t) EXPECT_LE(degree(g, res.nets[0].edges, v), 2) << v;
}

// Both nets' direct runs lie along the same strip; one must take its detour.
TEST(RouteNets, TwoNetsNeverLieAlongTheSameStrip)
{
    fx::problem pr;
    auto& g = pr.g;
    const int a0 = fx::add_node(g);
    const int a1 = fx::add_node(g);
    const int b0 = fx::add_node(g);
    const int b1 = fx::add_node(g);
    const int bd = fx::add_node(g);
    const int a_direct = fx::add_edge(g, a0, a1, chitri::edge_kind::run, 1);
    const int b_direct = fx::add_edge(g, b0, b1, chitri::edge_kind::run, 1);
    fx::add_edge(g, b0, bd, chitri::edge_kind::run, 2);
    fx::add_edge(g, bd, b1, chitri::edge_kind::run, 2);
    g.edge_space.assign(g.edges.size(), {});
    g.edge_space[a_direct] = {0};
    g.edge_space[b_direct] = {0};
    g.space_count = 1;
    pr.terminals = {{"PWR", {a0, a1}}, {"GND", {b0, b1}}};
    const auto res = chitri::route_nets(g, pr.terminals, chitri::params{});
    EXPECT_TRUE(res.converged);
    EXPECT_EQ(res.nets[0].edges, std::vector<int>{a_direct});
    EXPECT_EQ(std::count(res.nets[1].edges.begin(), res.nets[1].edges.end(), b_direct), 0);
}

TEST(RouteNets, PogoTakenOnlyWhenCheap)
{
    fx::pogo_ids id{};
    const auto pr = fx::pogo_or_hinge(id);
    chitri::params p;
    p.wHinge = 5;

    p.wPogo = 1;
    auto res = chitri::route_nets(pr.g, pr.terminals, p);
    ASSERT_EQ(res.nets.size(), 1u);
    EXPECT_EQ(res.nets[0].edges, std::vector<int>{id.pogo});

    p.wPogo = 100;
    res = chitri::route_nets(pr.g, pr.terminals, p);
    ASSERT_EQ(res.nets.size(), 1u);
    EXPECT_EQ(sorted(res.nets[0].edges), sorted({id.hinge, id.run}));
}

TEST(RouteNets, SharedBottleneckStopsUnconverged)
{
    const auto pr = fx::bottleneck();
    chitri::params p;
    p.maxIterations = 12;
    const auto res = chitri::route_nets(pr.g, pr.terminals, p);
    EXPECT_FALSE(res.converged);
    EXPECT_EQ(res.iterations, 12);
    ASSERT_EQ(res.nets.size(), 2u);
    EXPECT_EQ(res.nets[0].edges.size(), 2u);
    EXPECT_EQ(res.nets[1].edges.size(), 2u);
}

TEST(RouteNets, NoNetsConvergesAtOnce)
{
    const auto res = chitri::route_nets(chitri::routing_graph{}, {}, chitri::params{});
    EXPECT_TRUE(res.nets.empty());
    EXPECT_TRUE(res.converged);
}

TEST(RouteNets, SingleTerminalNetHasNoEdges)
{
    fx::diamond_ids id{};
    auto pr = fx::diamond(id);
    pr.terminals = {{"LONE", {id.s}}};
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 1u);
    EXPECT_TRUE(res.nets[0].edges.empty());
    EXPECT_TRUE(res.converged);
}

TEST(RouteNets, UnreachableTerminalIsLeftOut)
{
    fx::diamond_ids id{};
    auto pr = fx::diamond(id);
    const int island = fx::add_node(pr.g);
    pr.terminals = {{"SIG", {id.s, island, id.t}}};
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 1u);
    EXPECT_EQ(sorted(res.nets[0].edges), sorted({id.sa, id.at}));
}

TEST(RouteNets, CableRunsStraightBetweenPads)
{
    fx::stitch_ids id{};
    const auto pr = fx::stitch(id);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_TRUE(res.converged);
    EXPECT_EQ(res.nets[0].edges, std::vector<int>{id.direct});
}

// A run into a hole is locked there: it goes through, it does not carry on along the top.
TEST(RouteNets, CableRunningIntoAHoleGoesThrough)
{
    fx::stitch_ids id{};
    const auto pr = fx::stitch(id);
    std::vector<char> disabled(pr.g.edges.size(), 0);
    disabled[id.direct] = 1;
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{}, disabled);
    auto edges = res.nets[0].edges;
    std::sort(edges.begin(), edges.end());
    std::vector<int> want{id.pad_a, id.through1, id.bottom_run, id.through2, id.pad_b};
    std::sort(want.begin(), want.end());
    EXPECT_EQ(edges, want);
}

// Crossing a pin, turning back and crossing it again would let a cable bend without being locked.
TEST(RouteNets, CablePassesEachHoleOrPinOnce)
{
    chitri::routing_graph g;
    const int s = fx::add_node(g);
    const int t = fx::add_node(g);
    const int pin = g.resource_count;
    const int p = fx::add_node(g, pin);
    const int q = fx::add_node(g, pin);
    const int y = fx::add_node(g);
    g.nodes[p].kind = chitri::node_kind::pogo_end;
    g.nodes[q].kind = chitri::node_kind::pogo_end;
    fx::add_edge(g, s, p, chitri::edge_kind::run, 1);
    fx::add_edge(g, p, q, chitri::edge_kind::pogo, 0);
    fx::add_edge(g, q, y, chitri::edge_kind::run, 1);
    fx::add_edge(g, y, q, chitri::edge_kind::run, 1);
    fx::add_edge(g, p, t, chitri::edge_kind::run, 1);
    const int direct = fx::add_edge(g, s, t, chitri::edge_kind::run, 100);
    const auto res = chitri::route_nets(g, {{"SIG", {s, t}}}, chitri::params{});
    EXPECT_EQ(res.nets[0].edges, std::vector<int>{direct});
}

TEST(RouteNets, SecondNetJoinsAnOpenConnector)
{
    fx::connector_ids id{};
    const auto pr = fx::two_connectors(id);
    chitri::params p;
    p.wPogo = 1;
    p.wConnector = 0;
    auto gnd = chitri::route_nets(pr.g, pr.terminals, p).nets[1].edges;
    EXPECT_NE(std::find(gnd.begin(), gnd.end(), id.gnd_pin1), gnd.end());

    p.wConnector = 10;
    gnd = chitri::route_nets(pr.g, pr.terminals, p).nets[1].edges;
    EXPECT_NE(std::find(gnd.begin(), gnd.end(), id.gnd_pin0), gnd.end());
    EXPECT_EQ(std::find(gnd.begin(), gnd.end(), id.gnd_pin1), gnd.end());
}

TEST(RouteNets, DisabledEdgesAreNeverUsed)
{
    fx::connector_ids id{};
    const auto pr = fx::two_connectors(id);
    std::vector<char> disabled(pr.g.edges.size(), 0);
    disabled[id.gnd_pin1] = 1;
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{}, disabled);
    const auto& gnd = res.nets[1].edges;
    EXPECT_EQ(std::find(gnd.begin(), gnd.end(), id.gnd_pin1), gnd.end());
    EXPECT_NE(std::find(gnd.begin(), gnd.end(), id.gnd_pin0), gnd.end());
}

}  // namespace
