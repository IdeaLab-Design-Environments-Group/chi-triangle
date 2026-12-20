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

TEST(RouteNets, ThreeTerminalNetIsATreeTouchingAll)
{
    fx::star_ids id{};
    const auto pr = fx::star(id);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_EQ(res.nets.size(), 1u);
    const auto& edges = res.nets[0].edges;
    const auto touched = nodes_of(pr.g, res.nets[0]);
    for (const int t : {id.t0, id.t1, id.t2}) EXPECT_EQ(touched.count(t), 1u);
    EXPECT_EQ(touched.count(id.x), 0u);
    EXPECT_EQ(edges.size() + 1, touched.size());  // connected with n-1 edges is a tree
    EXPECT_EQ(std::set<int>(edges.begin(), edges.end()).size(), edges.size());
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

// A cable lies on its side and goes through a hole only to change side.
TEST(RouteNets, CableStaysOnTopWhenItCan)
{
    fx::stitch_ids id{};
    const auto pr = fx::stitch(id);
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{});
    ASSERT_TRUE(res.converged);
    auto edges = res.nets[0].edges;
    std::sort(edges.begin(), edges.end());
    std::vector<int> want{id.pad_a, id.top_run, id.pad_b};
    std::sort(want.begin(), want.end());
    EXPECT_EQ(edges, want);
}

TEST(RouteNets, CableGoesThroughToReachTheUnderside)
{
    fx::stitch_ids id{};
    const auto pr = fx::stitch(id);
    std::vector<char> disabled(pr.g.edges.size(), 0);
    disabled[id.top_run] = 1;
    const auto res = chitri::route_nets(pr.g, pr.terminals, chitri::params{}, disabled);
    auto edges = res.nets[0].edges;
    std::sort(edges.begin(), edges.end());
    std::vector<int> want{id.pad_a, id.through1, id.bottom_run, id.through2, id.pad_b};
    std::sort(want.begin(), want.end());
    EXPECT_EQ(edges, want);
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
