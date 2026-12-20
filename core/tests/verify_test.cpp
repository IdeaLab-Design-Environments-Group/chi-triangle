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

// A pogo pin sits on the inner side, so its lead reaches it from underneath.
TEST(Verify, PinLeadFromTheUndersideIsAccepted)
{
    fx::stitch_ids id{};
    auto pr = fx::stitch(id);
    pr.g.nodes[id.pb].kind = chitri::node_kind::pogo_end;
    pr.g.nodes[id.pb].side = chitri::layer_side::bottom;
    pr.g.edges.push_back({id.h1b, id.pb, chitri::edge_kind::pad, chitri::layer_side::bottom, 1, 0});
    const int lead = static_cast<int>(pr.g.edges.size()) - 1;
    const auto routes = all_edges_per_net(pr, {{id.pad_a, id.through1, lead}});
    const auto v = chitri::verify(pr.g, pr.terminals, routes, close_tol);
    EXPECT_TRUE(v.ok) << (v.messages.empty() ? "" : v.messages[0]);
}

// Cable splits at c, a hole: no solder point there.
TEST(Verify, CableSplittingAwayFromAPadIsRejected)
{
    fx::star_ids id{};
    const auto pr = fx::star(id);
    std::vector<int> star;
    for (int e = 0; e < 3; ++e) star.push_back(e);  // c-t0, c-t1, c-t2
    const auto v = chitri::verify(pr.g, pr.terminals, {{"SIG", star}}, close_tol);
    EXPECT_FALSE(v.ok);
}

TEST(Verify, PadOverItsCableLimitIsRejected)
{
    fx::problem pr;
    auto& g = pr.g;
    std::vector<int> t;
    for (int i = 0; i < 4; ++i) {
        t.push_back(fx::add_node(g));
        g.nodes.back().kind = chitri::node_kind::led_pad;
    }
    std::vector<int> edges;
    for (int i = 1; i < 4; ++i) edges.push_back(fx::add_edge(g, t[0], t[i], chitri::edge_kind::run, 1));
    pr.terminals = {{"SIG", t}};
    chitri::params p;
    p.ledPadCables = 2;
    EXPECT_FALSE(chitri::verify(g, pr.terminals, {{"SIG", edges}}, close_tol, p).ok);
    p.ledPadCables = 3;
    EXPECT_TRUE(chitri::verify(g, pr.terminals, {{"SIG", edges}}, close_tol, p).ok);
}

// PWR and GND laid along the same line on one face: one cable on top of the other.
TEST(Verify, CablesOfTwoNetsLyingTogetherAreRejected)
{
    fx::problem pr;
    auto& g = pr.g;
    const auto at = [&](double x, double y) {
        const int v = fx::add_node(g);
        g.nodes[v].face = 0;
        g.nodes[v].side = chitri::layer_side::top;
        g.nodes[v].pos = {x, y};
        return v;
    };
    const int a0 = at(0, 0);
    const int a1 = at(30, 0);
    const int b0 = at(5, 0.4);
    const int b1 = at(35, 0.4);
    const int c0 = at(5, 5);
    const int c1 = at(35, 5);
    const int ea = fx::add_edge(g, a0, a1, chitri::edge_kind::run, 30);
    const int eb = fx::add_edge(g, b0, b1, chitri::edge_kind::run, 30);
    const int ec = fx::add_edge(g, c0, c1, chitri::edge_kind::run, 30);
    for (const int e : {ea, eb, ec}) g.edges[e].side = chitri::layer_side::top;
    pr.terminals = {{"PWR", {a0, a1}}, {"GND", {b0, b1}}};
    EXPECT_FALSE(chitri::verify(g, pr.terminals, {{"PWR", {ea}}, {"GND", {eb}}}, close_tol).ok);
    pr.terminals[1] = {"GND", {c0, c1}};
    EXPECT_TRUE(chitri::verify(g, pr.terminals, {{"PWR", {ea}}, {"GND", {ec}}}, close_tol).ok);
}

// A pogo pin locks the cable the way a hole does: a cable that runs to a pin crosses on it.
TEST(Verify, CableBendingAtAPogoPinMustCrossOnIt)
{
    fx::problem pr;
    auto& g = pr.g;
    const int a = fx::add_node(g);
    const int pin = fx::add_node(g);
    const int pad = fx::add_node(g, -1, chitri::vec3::Zero());
    const int b = fx::add_node(g);
    g.nodes[pin].kind = g.nodes[pad].kind = chitri::node_kind::pogo_end;
    g.nodes[pad].resource = g.nodes[pin].resource;
    const int run_a = fx::add_edge(g, a, pin, chitri::edge_kind::run, 5);
    const int run_b = fx::add_edge(g, pin, b, chitri::edge_kind::run, 5);
    const int pogo = fx::add_edge(g, pin, pad, chitri::edge_kind::pogo, 0);
    const int run_c = fx::add_edge(g, pad, b, chitri::edge_kind::run, 5);
    for (auto& e : g.edges) e.side = e.kind == chitri::edge_kind::pogo ? chitri::layer_side::none : chitri::layer_side::bottom;
    pr.terminals = {{"PWR", {a, b}}};

    const auto bent = chitri::verify(pr.g, pr.terminals, all_edges_per_net(pr, {{run_a, run_b}}), close_tol);
    EXPECT_FALSE(bent.ok);
    const auto crossed = chitri::verify(pr.g, pr.terminals, all_edges_per_net(pr, {{run_a, pogo, run_c}}), close_tol);
    EXPECT_TRUE(crossed.ok) << (crossed.messages.empty() ? "" : crossed.messages[0]);
}

// Two nets reaching neighbouring pins of one housing from opposite sides pass each other at the
// pins. Allowed there, as the router allows it; the same cables ending at plain holes clash.
TEST(Verify, CablesMayPassAtNeighbouringPogoPins)
{
    const chitri::params p;
    const auto build = [&](chitri::node_kind end) {
        fx::problem pr;
        auto& g = pr.g;
        const auto at = [&](double x, double y, chitri::node_kind kind) {
            const int v = fx::add_node(g);
            g.nodes[v].pos = {x, y};
            g.nodes[v].kind = kind;
            g.nodes[v].side = chitri::layer_side::bottom;
            return v;
        };
        // from a real solve: pins 2.54 apart, cables arriving from opposite sides
        const int pin_a = at(41.88, 25.38, end);
        const int pin_b = at(43.15, 23.18, end);
        const int far_a = at(46.02, 12.39, chitri::node_kind::hole);
        const int far_b = at(39.47, 29.88, chitri::node_kind::hole);
        const int run_a = fx::add_edge(g, far_a, pin_a, chitri::edge_kind::run, 13.6);
        const int run_b = fx::add_edge(g, far_b, pin_b, chitri::edge_kind::run, 7.6);
        for (auto& e : g.edges) e.side = chitri::layer_side::bottom;
        pr.terminals = {{"PWR", {}}, {"GND", {}}};
        return std::pair{pr, std::vector<std::vector<int>>{{run_a}, {run_b}}};
    };
    const auto [pins, pin_routes] = build(chitri::node_kind::pogo_end);
    auto v = chitri::verify(pins.g, pins.terminals, all_edges_per_net(pins, pin_routes), close_tol, p);
    for (const auto& m : v.messages) EXPECT_EQ(m.find("same place"), std::string::npos) << m;
    const auto [holes, hole_routes] = build(chitri::node_kind::hole);
    v = chitri::verify(holes.g, holes.terminals, all_edges_per_net(holes, hole_routes), close_tol, p);
    ASSERT_FALSE(v.messages.empty());
    EXPECT_NE(v.messages[0].find("same place"), std::string::npos) << v.messages[0];
}

}  // namespace
