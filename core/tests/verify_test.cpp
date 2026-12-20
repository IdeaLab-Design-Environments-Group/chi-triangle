#include <gtest/gtest.h>

#include <vector>

#include "chitri/verify.hpp"
#include "fixtures.hpp"

namespace {

namespace fx = chitri::fixtures;

constexpr double close_tol = 0.5;

std::vector<chitri::net_route> all_edges_per_net(const fx::problem& pr,
                                                 const std::vector<std::vector<int>>& edges)
{
    std::vector<chitri::net_route> routes;
    for (std::size_t i = 0; i < pr.terminals.size(); ++i)
        routes.push_back({pr.terminals[i].net, edges[i]});
    return routes;
}

TEST(Verify, CorrectTwoNetResultIsOk)
{
    fx::crossing_ids id{};
    const auto pr = fx::crossing(id);
    const auto routes = all_edges_per_net(pr, {{id.a1m, id.mb1}, {id.a2d, id.db2}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_TRUE(v.ok);
    EXPECT_TRUE(v.shorts.empty());
    ASSERT_EQ(v.nets.size(), 2u);
    for (const auto& n : v.nets) {
        EXPECT_TRUE(n.connected);
        EXPECT_EQ(n.terminals, 2);
        EXPECT_EQ(n.reached, 2);
    }
    EXPECT_EQ(v.nets[0].net, "PWR");
    EXPECT_EQ(v.nets[1].net, "GND");
}

TEST(Verify, SharedEdgePathIsAShort)
{
    fx::crossing_ids id{};
    const auto pr = fx::crossing(id);
    const auto routes = all_edges_per_net(pr, {{id.a1m, id.mb1}, {id.a2m, id.mb2}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_FALSE(v.ok);
    ASSERT_EQ(v.shorts.size(), 1u);
    EXPECT_NE(v.shorts[0].find("PWR-GND short"), std::string::npos) << v.shorts[0];
}

TEST(Verify, SharedResourceWithoutSharedNodeIsAShort)
{
    const auto pr = fx::shared_hole();
    const auto routes = all_edges_per_net(pr, {{0, 1}, {2, 3}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_FALSE(v.ok);
    ASSERT_EQ(v.shorts.size(), 1u);
    EXPECT_NE(v.shorts[0].find("PWR-GND short"), std::string::npos) << v.shorts[0];
    ASSERT_EQ(v.nets.size(), 2u);
    EXPECT_TRUE(v.nets[0].connected);
    EXPECT_TRUE(v.nets[1].connected);
}

TEST(Verify, RemovedEdgeIsAnOpen)
{
    fx::crossing_ids id{};
    const auto pr = fx::crossing(id);
    const auto routes = all_edges_per_net(pr, {{id.a1m, id.mb1}, {id.a2d}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_FALSE(v.ok);
    EXPECT_TRUE(v.shorts.empty());
    ASSERT_EQ(v.nets.size(), 2u);
    EXPECT_TRUE(v.nets[0].connected);
    EXPECT_FALSE(v.nets[1].connected);
    EXPECT_LT(v.nets[1].reached, v.nets[1].terminals);
    EXPECT_EQ(v.nets[1].reached, 1);
    EXPECT_FALSE(v.messages.empty());
}

TEST(Verify, FarPogoDoesNotConduct)
{
    const auto pr = fx::pogo_pair(5.0);
    const auto v = chitri::verify(pr.g, pr.terminals, all_edges_per_net(pr, {{0}}), close_tol);
    EXPECT_FALSE(v.ok);
    ASSERT_EQ(v.nets.size(), 1u);
    EXPECT_FALSE(v.nets[0].connected);
    EXPECT_EQ(v.nets[0].reached, 1);
}

TEST(Verify, ClosePogoConducts)
{
    const auto pr = fx::pogo_pair(0.1);
    const auto v = chitri::verify(pr.g, pr.terminals, all_edges_per_net(pr, {{0}}), close_tol);
    EXPECT_TRUE(v.ok);
    ASSERT_EQ(v.nets.size(), 1u);
    EXPECT_TRUE(v.nets[0].connected);
}

TEST(Verify, NoNetsIsOk)
{
    const auto v = chitri::verify(chitri::routing_graph{}, {}, {}, close_tol);
    EXPECT_TRUE(v.ok);
    EXPECT_TRUE(v.nets.empty());
}

TEST(Verify, CableBendingAtAHoleMustGoThrough)
{
    fx::stitch_ids id{};
    const auto pr = fx::stitch(id);
    EXPECT_TRUE(chitri::verify(pr.g, pr.terminals, all_edges_per_net(pr, {{id.direct}}), close_tol).ok);
    const auto through = all_edges_per_net(pr, {{id.pad_a, id.through1, id.bottom_run, id.through2, id.pad_b}});
    EXPECT_TRUE(chitri::verify(pr.g, pr.terminals, through, close_tol).ok);

    const auto bent = all_edges_per_net(pr, {{id.pad_a, id.top_run, id.pad_b}});
    const auto v = chitri::verify(pr.g, pr.terminals, bent, close_tol);
    EXPECT_FALSE(v.ok);
    EXPECT_TRUE(v.nets[0].connected);
    ASSERT_FALSE(v.messages.empty());
    EXPECT_NE(v.messages[0].find("does not go through"), std::string::npos) << v.messages[0];
}

TEST(Verify, PadReachedFromTheUndersideIsRejected)
{
    fx::stitch_ids id{};
    auto pr = fx::stitch(id);
    pr.g.edges[id.pad_b].side = chitri::layer_side::bottom;
    const auto routes = all_edges_per_net(pr, {{id.pad_a, id.through1, id.bottom_run, id.through2, id.pad_b}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_FALSE(v.ok);
    ASSERT_FALSE(v.messages.empty());
    EXPECT_NE(v.messages[0].find("top"), std::string::npos) << v.messages[0];
}

}  // namespace
